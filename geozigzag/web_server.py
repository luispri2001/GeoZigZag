#!/usr/bin/env python3
"""Serve GeoZigzag static assets, robot coverage and cached geospatial APIs."""

from __future__ import annotations

import argparse
from functools import partial
import json
import math
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from dataclasses import dataclass
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Iterable, Any
from urllib.parse import parse_qs, unquote, urlparse

EARTH_RADIUS_M = 6_378_137.0
BUILDING_TILE_DEG = 0.0012  # Must match HTML constant.
REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_OUT_DIR = REPO_ROOT / "web" / "osm_semantic_cache"
DEFAULT_DEM_CACHE = REPO_ROOT / "data" / "dem_cache" / "terrarium"
DEFAULT_CATASTRO_CACHE = REPO_ROOT / "data" / "catastro_cache"
ENDPOINTS = [
    "https://overpass-api.de/api/interpreter",
    "https://overpass.private.coffee/api/interpreter",
    "https://overpass.kumi.systems/api/interpreter",
    "https://overpass.openstreetmap.ru/api/interpreter",
    "https://overpass.osm.ch/api/interpreter",
    # z.overpass-api.de often returns HTTP 406 for some clients/queries; keep it last.
    "https://z.overpass-api.de/api/interpreter",
]
USER_AGENT = "GeoZigzag/3.0 (+local route planning)"
SEMANTIC_CACHE_LOCK = threading.Lock()


@dataclass(frozen=True)
class BBox:
    south: float
    west: float
    north: float
    east: float

    def as_dict(self) -> dict[str, float]:
        return {
            "south": self.south,
            "west": self.west,
            "north": self.north,
            "east": self.east,
        }


def sample_dem_grid(
    elevation_model: Any, bbox: BBox, rows: int, cols: int
) -> list[list[float]]:
    """Sample cell-centre elevations for the browser's local cost grid."""
    if bbox.south >= bbox.north or bbox.west >= bbox.east:
        raise ValueError("Invalid DEM bounding-box order.")
    if rows < 2 or cols < 2:
        raise ValueError("DEM grid needs at least two rows and columns.")
    if rows * cols > 40_000:
        raise ValueError("DEM grid exceeds the 40,000-cell safety limit.")
    values: list[list[float]] = []
    for row in range(rows):
        latitude = bbox.south + (row + 0.5) / rows * (bbox.north - bbox.south)
        value_row: list[float] = []
        for col in range(cols):
            longitude = bbox.west + (col + 0.5) / cols * (bbox.east - bbox.west)
            elevation = float(elevation_model.elevation_m(latitude, longitude))
            if not math.isfinite(elevation):
                raise ValueError(f"DEM returned a non-finite value at ({row}, {col}).")
            value_row.append(elevation)
        values.append(value_row)
    return values


def build_elevation_model(
    *,
    terrain_world: str | Path | None = None,
    dem_geotiff: str | Path | None = None,
    default_real_dem: bool = True,
    dem_cache: str | Path = DEFAULT_DEM_CACHE,
    dem_zoom: int = 15,
) -> Any | None:
    """Configure one explicit DEM source or the real public default."""
    from geozigzag.elevation import (
        GeoTiffElevation,
        MapboxTerrainRgbDirectory,
        TerrariumTileElevation,
    )

    if terrain_world:
        return MapboxTerrainRgbDirectory.from_terrain_world(terrain_world)
    if dem_geotiff:
        return GeoTiffElevation(dem_geotiff)
    if default_real_dem:
        return TerrariumTileElevation(dem_cache, zoom=dem_zoom)
    return None


def public_dem_provenance(model: Any | None) -> dict[str, Any]:
    """Remove local filesystem paths before returning provenance to browsers."""
    provenance = model.provenance() if model is not None else {}
    private_keys = {"dem_directory", "cache_directory", "path"}
    return {key: value for key, value in provenance.items() if key not in private_keys}


def tile_key(x: int, y: int) -> str:
    return f"{x}:{y}"


def tile_filename(key: str) -> str:
    return "tile_" + key.replace(":", "_") + ".json"


def tiles_for_bbox(bbox: BBox) -> list[tuple[str, BBox]]:
    west = math.floor(bbox.west / BUILDING_TILE_DEG)
    east = math.floor(bbox.east / BUILDING_TILE_DEG)
    south = math.floor(bbox.south / BUILDING_TILE_DEG)
    north = math.floor(bbox.north / BUILDING_TILE_DEG)
    out: list[tuple[str, BBox]] = []
    for y in range(south, north + 1):
        for x in range(west, east + 1):
            key = tile_key(x, y)
            out.append(
                (
                    key,
                    BBox(
                        south=y * BUILDING_TILE_DEG,
                        west=x * BUILDING_TILE_DEG,
                        north=(y + 1) * BUILDING_TILE_DEG,
                        east=(x + 1) * BUILDING_TILE_DEG,
                    ),
                )
            )
    return out


def overpass_query(bbox: BBox, server_timeout: int = 60) -> str:
    b = bbox
    # Keep the query explicit instead of nwr[] so old Overpass instances behave consistently.
    return (
        f"[out:json][timeout:{max(10, int(server_timeout))}];\n"
        "(\n"
        f'  way["building"]({b.south:.8f},{b.west:.8f},{b.north:.8f},{b.east:.8f});\n'
        f'  relation["building"]({b.south:.8f},{b.west:.8f},{b.north:.8f},{b.east:.8f});\n'
        f'  way["natural"="water"]({b.south:.8f},{b.west:.8f},{b.north:.8f},{b.east:.8f});\n'
        f'  relation["natural"="water"]({b.south:.8f},{b.west:.8f},{b.north:.8f},{b.east:.8f});\n'
        f'  way["landuse"="reservoir"]({b.south:.8f},{b.west:.8f},{b.north:.8f},{b.east:.8f});\n'
        f'  relation["landuse"="reservoir"]({b.south:.8f},{b.west:.8f},{b.north:.8f},{b.east:.8f});\n'
        f'  way["natural"="wood"]({b.south:.8f},{b.west:.8f},{b.north:.8f},{b.east:.8f});\n'
        f'  relation["natural"="wood"]({b.south:.8f},{b.west:.8f},{b.north:.8f},{b.east:.8f});\n'
        f'  way["landuse"="forest"]({b.south:.8f},{b.west:.8f},{b.north:.8f},{b.east:.8f});\n'
        f'  relation["landuse"="forest"]({b.south:.8f},{b.west:.8f},{b.north:.8f},{b.east:.8f});\n'
        f'  way["natural"="scrub"]({b.south:.8f},{b.west:.8f},{b.north:.8f},{b.east:.8f});\n'
        f'  relation["natural"="scrub"]({b.south:.8f},{b.west:.8f},{b.north:.8f},{b.east:.8f});\n'
        f'  way["natural"="shrubbery"]({b.south:.8f},{b.west:.8f},{b.north:.8f},{b.east:.8f});\n'
        f'  relation["natural"="shrubbery"]({b.south:.8f},{b.west:.8f},{b.north:.8f},{b.east:.8f});\n'
        f'  way["natural"="heath"]({b.south:.8f},{b.west:.8f},{b.north:.8f},{b.east:.8f});\n'
        f'  relation["natural"="heath"]({b.south:.8f},{b.west:.8f},{b.north:.8f},{b.east:.8f});\n'
        f'  way["landcover"="shrubs"]({b.south:.8f},{b.west:.8f},{b.north:.8f},{b.east:.8f});\n'
        f'  relation["landcover"="shrubs"]({b.south:.8f},{b.west:.8f},{b.north:.8f},{b.east:.8f});\n'
        ");\n"
        "out geom;"
    )


def _read_http_error(exc: urllib.error.HTTPError) -> str:
    try:
        body = exc.read().decode("utf-8", errors="replace")
        body = " ".join(body.split())
        return f"HTTP {exc.code}: {body[:220]}"
    except Exception:
        return f"HTTP {exc.code}: {exc.reason}"


def post_overpass(endpoint: str, query: str, timeout: int) -> dict[str, Any]:
    """Try several Overpass request encodings.

    Some public mirrors reject one encoding with 406 but accept another.  We
    therefore try: POST form, POST raw query, and GET as a last resort.
    """
    headers_base = {
        "User-Agent": USER_AGENT,
        "Accept": "application/json,text/plain,*/*",
    }
    attempts: list[tuple[str, str, bytes | None, dict[str, str]]] = []
    attempts.append(
        (
            "POST form",
            endpoint,
            urllib.parse.urlencode({"data": query}).encode("utf-8"),
            {
                **headers_base,
                "Content-Type": "application/x-www-form-urlencoded; charset=UTF-8",
            },
        )
    )
    attempts.append(
        (
            "POST raw",
            endpoint,
            query.encode("utf-8"),
            {**headers_base, "Content-Type": "text/plain; charset=UTF-8"},
        )
    )
    # GET can be useful for tiny tile queries and for mirrors that dislike POST.
    attempts.append(
        (
            "GET",
            endpoint + "?" + urllib.parse.urlencode({"data": query}),
            None,
            headers_base,
        )
    )

    errors: list[str] = []
    for label, url, body, headers in attempts:
        try:
            req = urllib.request.Request(
                url,
                data=body,
                headers=headers,
                method="POST" if body is not None else "GET",
            )
            with urllib.request.urlopen(req, timeout=timeout) as response:
                payload = response.read()
            return json.loads(payload.decode("utf-8"))
        except urllib.error.HTTPError as exc:
            errors.append(f"{label}: {_read_http_error(exc)}")
        except (
            urllib.error.URLError,
            TimeoutError,
            json.JSONDecodeError,
            OSError,
        ) as exc:
            errors.append(f"{label}: {exc}")
            break
    raise RuntimeError("; ".join(errors))


def close_ring(ring: list[tuple[float, float]]) -> list[list[float]]:
    clean = [
        [float(lat), float(lon)]
        for lat, lon in ring
        if math.isfinite(lat) and math.isfinite(lon)
    ]
    if len(clean) < 3:
        return []
    if (
        abs(clean[0][0] - clean[-1][0]) > 1e-10
        or abs(clean[0][1] - clean[-1][1]) > 1e-10
    ):
        clean.append([clean[0][0], clean[0][1]])
    return clean if len(clean) >= 4 else []


def same_ll(a: list[float], b: list[float], eps: float = 1e-9) -> bool:
    return abs(a[0] - b[0]) <= eps and abs(a[1] - b[1]) <= eps


def join_outer_fragments(fragments: list[list[list[float]]]) -> list[list[list[float]]]:
    remaining = [frag[:] for frag in fragments if len(frag) >= 2]
    rings: list[list[list[float]]] = []
    while remaining:
        ring = remaining.pop(0)
        changed = True
        while changed:
            changed = False
            for i, frag in enumerate(remaining):
                if same_ll(ring[-1], frag[0]):
                    ring = ring + frag[1:]
                elif same_ll(ring[-1], frag[-1]):
                    ring = ring + list(reversed(frag[:-1]))
                elif same_ll(ring[0], frag[-1]):
                    ring = frag[:-1] + ring
                elif same_ll(ring[0], frag[0]):
                    ring = list(reversed(frag[1:])) + ring
                else:
                    continue
                remaining.pop(i)
                changed = True
                break
        closed = close_ring([(lat, lon) for lat, lon in ring])
        if closed:
            rings.append(closed)
    return rings


def route_bbox(ring: list[list[float]]) -> dict[str, float]:
    return {
        "south": min(p[0] for p in ring),
        "west": min(p[1] for p in ring),
        "north": max(p[0] for p in ring),
        "east": max(p[1] for p in ring),
    }


def bbox_overlap(a: dict[str, float], b: BBox) -> bool:
    return not (
        a["east"] < b.west
        or a["west"] > b.east
        or a["north"] < b.south
        or a["south"] > b.north
    )


def semantic_kind(tags: dict[str, Any]) -> str | None:
    if tags.get("building"):
        return "building"
    if tags.get("natural") == "water" or tags.get("landuse") == "reservoir":
        return "water"
    if tags.get("natural") == "wood" or tags.get("landuse") == "forest":
        return "forest"
    if (
        tags.get("natural") in {"scrub", "shrubbery", "heath"}
        or tags.get("landcover") == "shrubs"
    ):
        return "scrub"
    return None


def clip_ring_to_bbox(ring: list[list[float]], bbox: BBox) -> list[list[float]]:
    points = close_ring([(point[0], point[1]) for point in ring])
    points = points[:-1] if points else []

    def clip(inside: Any, intersect: Any) -> None:
        nonlocal points
        if not points:
            return
        output: list[list[float]] = []
        previous = points[-1]
        for current in points:
            current_inside = inside(current)
            previous_inside = inside(previous)
            if current_inside:
                if not previous_inside:
                    output.append(intersect(previous, current))
                output.append(current)
            elif previous_inside:
                output.append(intersect(previous, current))
            previous = current
        points = output

    def at_lon(first: list[float], second: list[float], lon: float) -> list[float]:
        ratio = (lon - first[1]) / ((second[1] - first[1]) or 1e-15)
        return [first[0] + (second[0] - first[0]) * ratio, lon]

    def at_lat(first: list[float], second: list[float], lat: float) -> list[float]:
        ratio = (lat - first[0]) / ((second[0] - first[0]) or 1e-15)
        return [lat, first[1] + (second[1] - first[1]) * ratio]

    clip(lambda point: point[1] >= bbox.west, lambda a, b: at_lon(a, b, bbox.west))
    clip(lambda point: point[1] <= bbox.east, lambda a, b: at_lon(a, b, bbox.east))
    clip(lambda point: point[0] >= bbox.south, lambda a, b: at_lat(a, b, bbox.south))
    clip(lambda point: point[0] <= bbox.north, lambda a, b: at_lat(a, b, bbox.north))
    return close_ring([(point[0], point[1]) for point in points])


def polygon_area_center(ring: list[list[float]]) -> tuple[float, list[float]]:
    """Return approximate metric area and an area-weighted WGS84 center."""
    points = ring[:-1] if len(ring) > 1 and same_ll(ring[0], ring[-1]) else ring
    origin_lat = sum(point[0] for point in points) / len(points)
    origin_lon = sum(point[1] for point in points) / len(points)
    scale = math.cos(math.radians(origin_lat))
    xy = [
        (
            math.radians(lon - origin_lon) * EARTH_RADIUS_M * scale,
            math.radians(lat - origin_lat) * EARTH_RADIUS_M,
        )
        for lat, lon in points
    ]
    twice_area = 0.0
    center_x = 0.0
    center_y = 0.0
    for first, second in zip(xy, xy[1:] + xy[:1]):
        cross = first[0] * second[1] - second[0] * first[1]
        twice_area += cross
        center_x += (first[0] + second[0]) * cross
        center_y += (first[1] + second[1]) * cross
    area_m2 = abs(twice_area) / 2.0
    if abs(twice_area) > 1e-9:
        center_x /= 3.0 * twice_area
        center_y /= 3.0 * twice_area
    else:
        center_x = sum(point[0] for point in xy) / len(xy)
        center_y = sum(point[1] for point in xy) / len(xy)
    center = [
        origin_lat + math.degrees(center_y / EARTH_RADIUS_M),
        origin_lon + math.degrees(center_x / (EARTH_RADIUS_M * max(scale, 1e-9))),
    ]
    return area_m2, center


def parse_semantic_features(
    data: dict[str, Any], tile_bbox: BBox
) -> list[dict[str, Any]]:
    features: list[dict[str, Any]] = []
    seen: set[str] = set()

    def add_feature(prefix: str, tags: dict[str, Any], ring: list[list[float]]) -> None:
        ring = clip_ring_to_bbox(ring, tile_bbox)
        if not ring:
            return
        kind = semantic_kind(tags)
        if kind is None:
            return
        bbox = route_bbox(ring)
        if not bbox_overlap(bbox, tile_bbox):
            return
        key = f"{prefix}/{kind}:" + "|".join(f"{p[0]:.7f},{p[1]:.7f}" for p in ring[:4])
        if key in seen:
            return
        seen.add(key)
        area_m2, center = polygon_area_center(ring)
        if area_m2 < 1.0:
            return
        features.append(
            {
                "id": key,
                "source": "OpenStreetMap",
                "kind": kind,
                "name": tags.get("name"),
                "ring": ring,
                "bbox": bbox,
                "center": center,
                "areaM2": area_m2,
            }
        )

    for el in data.get("elements", []):
        tags = el.get("tags", {})
        if (
            el.get("type") == "way"
            and semantic_kind(tags)
            and isinstance(el.get("geometry"), list)
        ):
            ring = close_ring(
                [
                    (float(p["lat"]), float(p["lon"]))
                    for p in el["geometry"]
                    if "lat" in p and "lon" in p
                ]
            )
            add_feature(f"way/{el.get('id')}", tags, ring)

    for el in data.get("elements", []):
        tags = el.get("tags", {})
        if el.get("type") != "relation" or semantic_kind(tags) is None:
            continue
        fragments: list[list[list[float]]] = []
        for m in el.get("members", []) or []:
            if m.get("role") not in (None, "", "outer"):
                continue
            geom = m.get("geometry")
            if not isinstance(geom, list):
                continue
            frag = [
                [float(p["lat"]), float(p["lon"])]
                for p in geom
                if "lat" in p and "lon" in p
            ]
            if len(frag) >= 2:
                fragments.append(frag)
        for ring in join_outer_fragments(fragments):
            add_feature(f"relation/{el.get('id')}", tags, ring)

    return features


def _try_download_bbox(
    bbox: BBox, timeout: int, retries: int, sleep_s: float, label: str = "bbox"
) -> list[dict[str, Any]]:
    last_error: str | None = None
    query = overpass_query(bbox, server_timeout=max(timeout, 30))
    for attempt in range(retries + 1):
        for endpoint in ENDPOINTS:
            try:
                print(f"    Overpass {label}: {endpoint}", flush=True)
                data = post_overpass(endpoint, query, timeout=timeout)
                return parse_semantic_features(data, bbox)
            except Exception as exc:
                last_error = f"{endpoint}: {exc}"
                print(f"      failed: {last_error[:260]}", flush=True)
        if attempt < retries:
            time.sleep(sleep_s)
    raise RuntimeError(last_error or f"Could not download {label}")


def split_bbox(bbox: BBox, rows: int, cols: int) -> list[BBox]:
    out: list[BBox] = []
    lat_step = (bbox.north - bbox.south) / rows
    lon_step = (bbox.east - bbox.west) / cols
    for r in range(rows):
        for c in range(cols):
            out.append(
                BBox(
                    south=bbox.south + r * lat_step,
                    west=bbox.west + c * lon_step,
                    north=bbox.south + (r + 1) * lat_step,
                    east=bbox.west + (c + 1) * lon_step,
                )
            )
    return out


def download_bbox_robust(
    bbox: BBox, timeout: int, retries: int, sleep_s: float
) -> list[dict[str, Any]]:
    """Download a whole zone, falling back to smaller chunks if needed."""
    try:
        return _try_download_bbox(
            bbox, timeout=timeout, retries=retries, sleep_s=sleep_s, label="full bbox"
        )
    except Exception as first_error:
        print(f"Full bbox failed; trying 2x2 chunks. Reason: {first_error}", flush=True)

    buildings: list[dict[str, Any]] = []
    seen: set[str] = set()
    chunk_errors: list[str] = []
    for idx, chunk in enumerate(split_bbox(bbox, 2, 2), start=1):
        try:
            chunk_buildings = _try_download_bbox(
                chunk,
                timeout=timeout,
                retries=retries,
                sleep_s=sleep_s,
                label=f"chunk {idx}/4",
            )
            for b in chunk_buildings:
                bid = str(b.get("id", ""))
                if bid and bid not in seen:
                    seen.add(bid)
                    buildings.append(b)
            time.sleep(sleep_s)
        except Exception as exc:
            chunk_errors.append(str(exc))
    if buildings or not chunk_errors:
        return buildings
    raise RuntimeError("; ".join(chunk_errors))


def cached_features(payload: dict[str, Any]) -> list[dict[str, Any]]:
    return list(payload.get("features", payload.get("buildings", [])))


def kind_counts(features: Iterable[dict[str, Any]]) -> dict[str, int]:
    counts = {"building": 0, "water": 0, "forest": 0, "scrub": 0}
    for feature in features:
        kind = str(feature.get("kind", "building"))
        if kind in counts:
            counts[kind] += 1
    return counts


def read_cached_bbox(out_dir: Path, bbox: BBox) -> list[dict[str, Any]] | None:
    """Return a complete cached bbox, or ``None`` when any tile is missing."""
    collected: dict[str, dict[str, Any]] = {}
    for key, _ in tiles_for_bbox(bbox):
        path = out_dir / tile_filename(key)
        if not path.exists():
            return None
        try:
            payload = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            return None
        for feature in cached_features(payload):
            if not bbox_overlap(feature.get("bbox", {}), bbox):
                continue
            collected.setdefault(str(feature.get("id")), feature)
    normalized_features: list[dict[str, Any]] = []
    for feature in collected.values():
        clipped = clip_ring_to_bbox(feature.get("ring", []), bbox)
        if not clipped:
            continue
        area_m2, center = polygon_area_center(clipped)
        if area_m2 < 1.0:
            continue
        normalized_features.append(
            {
                **feature,
                "ring": clipped,
                "bbox": route_bbox(clipped),
                "center": center,
                "areaM2": area_m2,
            }
        )
    return normalized_features


def tile_cover_bbox(bbox: BBox) -> BBox:
    """Return the tile-aligned area needed to make ``bbox`` fully cacheable."""
    tiles = tiles_for_bbox(bbox)
    return BBox(
        south=min(tile.south for _, tile in tiles),
        west=min(tile.west for _, tile in tiles),
        north=max(tile.north for _, tile in tiles),
        east=max(tile.east for _, tile in tiles),
    )


def write_semantic_bbox_cache(
    out_dir: Path, bbox: BBox, features: list[dict[str, Any]]
) -> None:
    """Atomically store complete tile-aligned semantic query results."""
    out_dir.mkdir(parents=True, exist_ok=True)
    for key, tile_bbox in tiles_for_bbox(bbox):
        tile_features = [
            feature
            for feature in features
            if bbox_overlap(feature.get("bbox", {}), tile_bbox)
        ]
        payload = {
            "schema": "geozigzag-osm-semantic-tile-v2",
            "savedAt": int(time.time() * 1000),
            "tileKey": key,
            "tileDeg": BUILDING_TILE_DEG,
            "bbox": tile_bbox.as_dict(),
            "features": tile_features,
        }
        destination = out_dir / tile_filename(key)
        temporary = destination.with_suffix(".json.part")
        temporary.write_text(
            json.dumps(payload, ensure_ascii=False, separators=(",", ":")),
            encoding="utf-8",
        )
        temporary.replace(destination)


def download_and_cache_semantic_bbox(
    out_dir: Path, requested_bbox: BBox
) -> list[dict[str, Any]]:
    """Download complete OSM tiles once, then return data clipped to the request."""
    with SEMANTIC_CACHE_LOCK:
        cached = read_cached_bbox(out_dir, requested_bbox)
        if cached is not None:
            return cached
        coverage = tile_cover_bbox(requested_bbox)
        features = download_bbox_robust(coverage, timeout=25, retries=0, sleep_s=0.0)
        write_semantic_bbox_cache(out_dir, coverage, features)
        return read_cached_bbox(out_dir, requested_bbox) or []


class SemanticRequestHandler(SimpleHTTPRequestHandler):
    """Serve static files and proxy bounded semantic Overpass requests."""

    api_max_area_m2 = 9_000_000.0
    catastro_max_area_m2 = 4_000_000.0
    elevation_model: Any | None = None
    catastro_source: Any | None = None
    phase2_runs_dir: Path | None = None
    phase2_bag_roots: list[Path] | None = None
    phase2_job_manager: Any | None = None
    auto_recon_manager: Any | None = None

    def end_headers(self) -> None:
        if not urlparse(self.path).path.startswith("/api/"):
            self.send_header("Cache-Control", "no-store")
        super().end_headers()

    def _json_response(self, status: int, payload: Any) -> None:
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _effective_phase2_runs_dir(self) -> Path:
        if self.phase2_runs_dir is not None:
            return Path(self.phase2_runs_dir).expanduser()
        from geozigzag.phase2_web_api import DEFAULT_PHASE2_RUNS_DIR

        return DEFAULT_PHASE2_RUNS_DIR

    def _effective_phase2_bag_roots(self) -> list[Path]:
        if self.phase2_bag_roots is not None:
            return [Path(root).expanduser() for root in self.phase2_bag_roots]
        from geozigzag.phase2_recordings import DEFAULT_PHASE2_BAG_ROOT

        return [DEFAULT_PHASE2_BAG_ROOT]

    def _effective_phase2_job_manager(self) -> Any:
        if self.phase2_job_manager is None:
            raise RuntimeError("Phase 2 background jobs are not configured on this server.")
        return self.phase2_job_manager

    def _effective_auto_recon_manager(self) -> Any:
        if self.auto_recon_manager is None:
            from geozigzag.auto_recon_api import AutoReconManager

            SemanticRequestHandler.auto_recon_manager = AutoReconManager()
        return self.auto_recon_manager

    def _read_optional_json_body(self, *, max_bytes: int = 128_000) -> dict[str, Any]:
        length = int(self.headers.get("Content-Length", "0"))
        if length == 0:
            return {}
        return self._read_json_body(max_bytes=max_bytes)

    def _read_json_body(self, *, max_bytes: int = 128_000) -> dict[str, Any]:
        length = int(self.headers.get("Content-Length", "0"))
        if not 0 < length <= max_bytes:
            raise ValueError(f"Request must contain 1–{max_bytes:,} bytes.")
        if self.headers.get_content_type() != "application/json":
            raise ValueError("Use Content-Type: application/json.")
        return json.loads(self.rfile.read(length))

    def do_POST(self) -> None:
        path = urlparse(self.path).path
        if path == "/api/phase2/jobs":
            try:
                body = self._read_json_body(max_bytes=8_000)
                if not isinstance(body, dict):
                    raise ValueError("Expected a JSON object.")
                allowed = {"recording_id", "config_id", "experimental_proposal"}
                unknown = set(body) - allowed
                if unknown:
                    raise ValueError(f"Unsupported request field(s): {sorted(unknown)}")
                if "recording_id" not in body:
                    raise ValueError("recording_id is required.")
                job = self._effective_phase2_job_manager().start(
                    body["recording_id"],
                    body.get("config_id", "wildboar2_survey"),
                    body.get("experimental_proposal", False),
                )
                self._json_response(202, job)
            except KeyError as exc:
                self._json_response(404, {"error": str(exc)})
            except (ValueError, TypeError) as exc:
                self._json_response(400, {"error": str(exc)})
            except RuntimeError as exc:
                self._json_response(503, {"error": str(exc)})
            except Exception as exc:
                self.log_error("Phase 2 job creation failed: %s", exc)
                self._json_response(500, {"error": "Could not start Phase 2 processing."})
            return
        if path.startswith("/api/phase2/jobs/"):
            suffix = path[len("/api/phase2/jobs/") :]
            parts = [unquote(part) for part in suffix.split("/") if part]
            if len(parts) == 2 and parts[1] == "cancel":
                try:
                    job = self._effective_phase2_job_manager().cancel(parts[0])
                    self._json_response(202, job)
                except KeyError as exc:
                    self._json_response(404, {"error": str(exc)})
                except ValueError as exc:
                    self._json_response(400, {"error": str(exc)})
                except RuntimeError as exc:
                    self._json_response(503, {"error": str(exc)})
                except Exception as exc:
                    self.log_error("Phase 2 job cancellation failed: %s", exc)
                    self._json_response(500, {"error": "Could not cancel Phase 2 processing."})
                return
        if path == "/api/phase2/recordings/validate":
            try:
                from geozigzag.phase2_recordings import resolve_recording, validate_recording

                body = self._read_json_body(max_bytes=8_000)
                if not isinstance(body, dict) or set(body) != {"recording_id"}:
                    raise ValueError("Expected only a recording_id field.")
                recording_id = body.get("recording_id")
                recording = resolve_recording(self._effective_phase2_bag_roots(), recording_id)
                result = validate_recording(recording)
                self._json_response(200, {"recording_id": recording_id, **result})
            except KeyError as exc:
                self._json_response(404, {"error": str(exc)})
            except (ValueError, TypeError, OSError) as exc:
                self._json_response(400, {"error": str(exc)})
            except Exception as exc:
                self.log_error("Phase 2 recording validation failed: %s", exc)
                self._json_response(500, {"error": "Recording validation failed."})
            return
        if path == "/api/coverage":
            try:
                from geozigzag.robot_coverage import coverage_request

                result = coverage_request(self._read_json_body(max_bytes=128_000))
                self._json_response(200, result)
            except (ValueError, TypeError, KeyError, OverflowError) as exc:
                self._json_response(400, {"error": str(exc)})
            except Exception as exc:
                self.log_error("Coverage planning failed: %s", exc)
                self._json_response(
                    500, {"error": "Coverage planning failed. Check the server log."}
                )
            return
        if path == "/api/coverage/local":
            try:
                from geozigzag.robot_coverage import local_coverage_request

                result = local_coverage_request(self._read_json_body(max_bytes=256_000))
                self._json_response(200, result)
            except (ValueError, TypeError, KeyError, OverflowError) as exc:
                self._json_response(400, {"error": str(exc)})
            except Exception as exc:
                self.log_error("Local coverage planning failed: %s", exc)
                self._json_response(
                    500, {"error": "Local coverage planning failed. Check the server log."}
                )
            return
        if path == "/api/phase2/plan":
            try:
                from geozigzag.phase2_web_api import ParameterReviewError, replan_phase2_request

                body = self._read_json_body(max_bytes=2_000_000)
                result = replan_phase2_request(
                    body, runs_root=self._effective_phase2_runs_dir()
                )
                self._json_response(200, result)
            except ParameterReviewError as exc:
                self._json_response(400, {"error": str(exc), **exc.details})
            except KeyError as exc:
                self._json_response(404, {"error": str(exc)})
            except (ValueError, TypeError, OverflowError) as exc:
                self._json_response(400, {"error": str(exc)})
            except Exception as exc:
                self.log_error("Phase 2 planning failed: %s", exc)
                self._json_response(
                    500, {"error": "Phase 2 planning failed. Check the server log."}
                )
            return
        if path == "/api/auto-recon/robot/connect":
            try:
                body = self._read_optional_json_body(max_bytes=16_000)
                status = self._effective_auto_recon_manager().connect_robot(body)
                self._json_response(200, status)
            except (ValueError, TypeError) as exc:
                self._json_response(400, {"error": str(exc)})
            except Exception as exc:
                self.log_error("Auto-recon robot connect failed: %s", exc)
                self._json_response(500, {"error": f"Robot connection probe failed: {exc}"})
            return
        if path == "/api/auto-recon/sessions":
            try:
                body = self._read_optional_json_body(max_bytes=16_000)
                session = self._effective_auto_recon_manager().start_session(body)
                self._json_response(202, session)
            except (ValueError, TypeError) as exc:
                self._json_response(400, {"error": str(exc)})
            except RuntimeError as exc:
                self._json_response(409, {"error": str(exc)})
            except Exception as exc:
                self.log_error("Auto-recon session start failed: %s", exc)
                self._json_response(500, {"error": f"Failed to start automatic reconnaissance: {exc}"})
            return
        if path.startswith("/api/auto-recon/sessions/"):
            suffix = path[len("/api/auto-recon/sessions/") :]
            parts = [unquote(part) for part in suffix.split("/") if part]
            try:
                mgr = self._effective_auto_recon_manager()
                if len(parts) == 2 and parts[1] == "cancel":
                    self._json_response(200, mgr.cancel_session(parts[0]))
                    return
                if len(parts) == 2 and parts[1] == "plan":
                    body = self._read_optional_json_body(max_bytes=256_000)
                    self._json_response(200, mgr.plan_session_mission(parts[0], body))
                    return
                if len(parts) == 2 and parts[1] == "execute":
                    body = self._read_optional_json_body(max_bytes=32_000)
                    self._json_response(202, mgr.start_execution(parts[0], body))
                    return
                if len(parts) == 3 and parts[1] == "execution" and parts[2] == "cancel":
                    self._json_response(200, mgr.cancel_execution(parts[0]))
                    return
                self._json_response(404, {"error": "Unknown auto-recon action."})
            except KeyError as exc:
                self._json_response(404, {"error": str(exc)})
            except (ValueError, TypeError) as exc:
                self._json_response(400, {"error": str(exc)})
            except RuntimeError as exc:
                self._json_response(409, {"error": str(exc)})
            except Exception as exc:
                self.log_error("Auto-recon session POST failed: %s", exc)
                self._json_response(500, {"error": f"Auto-recon request failed: {exc}"})
            return
        self._json_response(404, {"error": "Unknown endpoint."})

    def do_GET(self) -> None:
        parsed = urlparse(self.path)
        if parsed.path == "/api/auto-recon/robot/status":
            try:
                query = parse_qs(parsed.query)
                refresh = query.get("refresh", ["0"])[0] in {"1", "true", "yes"}
                status = self._effective_auto_recon_manager().get_robot_status(refresh=refresh)
                self._json_response(200, status)
            except Exception as exc:
                self.log_error("Auto-recon robot status failed: %s", exc)
                self._json_response(500, {"error": f"Robot status unavailable: {exc}"})
            return
        if parsed.path == "/api/auto-recon/sessions":
            try:
                sessions = self._effective_auto_recon_manager().list_sessions()
                self._json_response(200, {"sessions": sessions, "count": len(sessions)})
            except Exception as exc:
                self.log_error("Auto-recon session list failed: %s", exc)
                self._json_response(500, {"error": f"Failed to list sessions: {exc}"})
            return
        if parsed.path.startswith("/api/auto-recon/sessions/"):
            suffix = parsed.path[len("/api/auto-recon/sessions/") :]
            parts = [unquote(seg) for seg in suffix.split("/") if seg]
            try:
                mgr = self._effective_auto_recon_manager()
                if len(parts) == 1:
                    self._json_response(200, mgr.get_session(parts[0]))
                    return
                if len(parts) == 2 and parts[1] == "execution":
                    self._json_response(200, mgr.get_execution(parts[0]))
                    return
                if len(parts) == 3 and parts[1] == "export":
                    export_path, content_type = mgr.resolve_export_file(parts[0], parts[2])
                    raw = export_path.read_bytes()
                    self.send_response(200)
                    self.send_header("Content-Type", content_type)
                    self.send_header("Content-Length", str(len(raw)))
                    self.send_header(
                        "Content-Disposition", f'attachment; filename="{export_path.name}"'
                    )
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    self.wfile.write(raw)
                    return
                self._json_response(404, {"error": "Unknown auto-recon session endpoint."})
            except ValueError as exc:
                self._json_response(400, {"error": str(exc)})
            except (KeyError, FileNotFoundError) as exc:
                self._json_response(404, {"error": str(exc)})
            except Exception as exc:
                self.log_error("Auto-recon GET failed: %s", exc)
                self._json_response(500, {"error": f"Auto-recon lookup failed: {exc}"})
            return
        if parsed.path == "/api/phase2/recordings":
            try:
                from geozigzag.phase2_recordings import discover_recordings

                recordings = discover_recordings(self._effective_phase2_bag_roots())
                self._json_response(200, {"recordings": recordings, "count": len(recordings)})
            except Exception as exc:
                self.log_error("Phase 2 recording catalog failed: %s", exc)
                self._json_response(500, {"error": "Recording catalog unavailable."})
            return
        if parsed.path == "/api/phase2/jobs":
            try:
                jobs = self._effective_phase2_job_manager().list()
                self._json_response(200, {"jobs": jobs, "count": len(jobs)})
            except RuntimeError as exc:
                self._json_response(503, {"error": str(exc)})
            except Exception as exc:
                self.log_error("Phase 2 job listing failed: %s", exc)
                self._json_response(500, {"error": "Phase 2 jobs are unavailable."})
            return
        if parsed.path.startswith("/api/phase2/jobs/"):
            job_id = unquote(parsed.path[len("/api/phase2/jobs/") :])
            try:
                job = self._effective_phase2_job_manager().get(job_id)
                self._json_response(200, job)
            except KeyError as exc:
                self._json_response(404, {"error": str(exc)})
            except ValueError as exc:
                self._json_response(400, {"error": str(exc)})
            except RuntimeError as exc:
                self._json_response(503, {"error": str(exc)})
            except Exception as exc:
                self.log_error("Phase 2 job lookup failed: %s", exc)
                self._json_response(500, {"error": "Phase 2 job is unavailable."})
            return
        if parsed.path == "/api/phase2/runs":
            try:
                from geozigzag.phase2_web_api import discover_phase2_runs

                runs = discover_phase2_runs(self._effective_phase2_runs_dir())
                self._json_response(200, {"runs": runs, "count": len(runs)})
            except Exception as exc:
                self._json_response(500, {"error": f"Failed to list Phase 2 runs: {exc}"})
            return
        if parsed.path.startswith("/api/phase2/runs/"):
            suffix = parsed.path[len("/api/phase2/runs/") :]
            parts = [unquote(seg) for seg in suffix.split("/") if seg]
            try:
                from geozigzag.phase2_web_api import load_phase2_run, resolve_run_asset

                runs_dir = self._effective_phase2_runs_dir()
                if len(parts) == 1:
                    data = load_phase2_run(runs_dir, parts[0])
                    self._json_response(200, data)
                    return
                if len(parts) == 3 and parts[1] == "asset":
                    asset_path, content_type = resolve_run_asset(
                        runs_dir, parts[0], parts[2]
                    )
                    raw = asset_path.read_bytes()
                    self.send_response(200)
                    self.send_header("Content-Type", content_type)
                    self.send_header("Content-Length", str(len(raw)))
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    self.wfile.write(raw)
                    return
                self._json_response(404, {"error": "Unknown Phase 2 run endpoint."})
            except ValueError as exc:
                self._json_response(400, {"error": str(exc)})
            except (KeyError, FileNotFoundError) as exc:
                self._json_response(404, {"error": str(exc)})
            except Exception as exc:
                self._json_response(500, {"error": f"Phase 2 run lookup failed: {exc}"})
            return
        if parsed.path == "/api/dem/status":
            model = self.elevation_model
            self._json_response(
                200,
                {
                    "available": model is not None,
                    "source": public_dem_provenance(model),
                },
            )
            return
        if parsed.path == "/api/dem/grid":
            try:
                if self.elevation_model is None:
                    self._json_response(
                        503,
                        {
                            "error": "No DEM configured. Restart the server with --terrain-world."
                        },
                    )
                    return
                query = parse_qs(parsed.query)
                bbox = BBox(
                    south=float(query["south"][0]),
                    west=float(query["west"][0]),
                    north=float(query["north"][0]),
                    east=float(query["east"][0]),
                )
                rows = int(query["rows"][0])
                cols = int(query["cols"][0])
                elevations = sample_dem_grid(self.elevation_model, bbox, rows, cols)
                self._json_response(
                    200,
                    {
                        "schema": "geozigzag-dem-grid-v1",
                        "bbox": bbox.as_dict(),
                        "rows": rows,
                        "cols": cols,
                        "elevations_m": elevations,
                        "source": public_dem_provenance(self.elevation_model),
                    },
                )
            except (KeyError, IndexError, TypeError, ValueError) as exc:
                self._json_response(400, {"error": str(exc)})
            except Exception as exc:
                self._json_response(502, {"error": f"DEM sampling failed: {exc}"})
            return
        if parsed.path == "/api/catastro/buildings":
            try:
                if self.catastro_source is None:
                    self._json_response(
                        503, {"error": "Catastro building service is disabled."}
                    )
                    return
                query = parse_qs(parsed.query)
                bbox = BBox(
                    south=float(query["south"][0]),
                    west=float(query["west"][0]),
                    north=float(query["north"][0]),
                    east=float(query["east"][0]),
                )
                if bbox.south >= bbox.north or bbox.west >= bbox.east:
                    raise ValueError("Invalid bounding-box order.")
                mid_lat = (bbox.south + bbox.north) / 2.0
                width = (
                    (bbox.east - bbox.west)
                    * 111_320.0
                    * max(0.2, math.cos(math.radians(mid_lat)))
                )
                height = (bbox.north - bbox.south) * 111_320.0
                if width * height > self.catastro_max_area_m2:
                    raise ValueError(
                        "Requested area exceeds the Catastro 4 km² safety limit."
                    )
                result = self.catastro_source.fetch(bbox)
                self._json_response(
                    200,
                    {
                        "schema": "geozigzag-catastro-buildings-response-v1",
                        "source": "Dirección General del Catastro",
                        "dataset": "Catastro INSPIRE Buildings (BU)",
                        "bbox": bbox.as_dict(),
                        "features": result.features,
                        "count": len(result.features),
                        "cached": result.cached,
                        "fetchedAtUnix": result.fetched_at_unix,
                        "queryEpsg": result.query_epsg,
                    },
                )
            except (KeyError, IndexError, TypeError, ValueError) as exc:
                self._json_response(400, {"error": str(exc)})
            except Exception as exc:
                self._json_response(
                    502, {"error": f"Catastro building download failed: {exc}"}
                )
            return
        if parsed.path != "/api/osm/semantic":
            super().do_GET()
            return
        try:
            query = parse_qs(parsed.query)
            bbox = BBox(
                south=float(query["south"][0]),
                west=float(query["west"][0]),
                north=float(query["north"][0]),
                east=float(query["east"][0]),
            )
            if bbox.south >= bbox.north or bbox.west >= bbox.east:
                raise ValueError("Invalid bounding-box order.")
            mid_lat = (bbox.south + bbox.north) / 2.0
            width = (
                (bbox.east - bbox.west)
                * 111_320.0
                * max(0.2, math.cos(math.radians(mid_lat)))
            )
            height = (bbox.north - bbox.south) * 111_320.0
            if width * height > self.api_max_area_m2:
                raise ValueError("Requested area exceeds the 9 km² safety limit.")
            features = read_cached_bbox(DEFAULT_OUT_DIR, bbox)
            source = "local semantic cache"
            if features is None:
                features = download_and_cache_semantic_bbox(DEFAULT_OUT_DIR, bbox)
                source = "OpenStreetMap/Overpass (cached)"
            self._json_response(
                200,
                {
                    "schema": "geozigzag-osm-semantic-response-v1",
                    "source": source,
                    "bbox": bbox.as_dict(),
                    "features": features,
                    "counts": kind_counts(features),
                },
            )
        except (KeyError, IndexError, TypeError, ValueError) as exc:
            self._json_response(400, {"error": str(exc)})
        except Exception as exc:
            self._json_response(502, {"error": f"Overpass download failed: {exc}"})


def serve(
    port: int,
    auto_port: bool = True,
    max_port_tries: int = 20,
    terrain_world: str | Path | None = None,
    dem_geotiff: str | Path | None = None,
    default_real_dem: bool = True,
    dem_cache: str | Path = DEFAULT_DEM_CACHE,
    dem_zoom: int = 15,
    catastro_enabled: bool = True,
    catastro_cache: str | Path = DEFAULT_CATASTRO_CACHE,
    catastro_cache_days: float = 7.0,
    phase2_runs_dir: str | Path | None = None,
    phase2_bag_roots: list[str | Path] | None = None,
    phase2_jobs_dir: str | Path | None = None,
    auto_recon_dir: str | Path | None = None,
    robot_ns: str = "/wildboar_sim",
    ros_domain_id: int = 221,
    use_sim_time: bool = True,
    sim_setup_script: str | Path | None = None,
    host: str = "0.0.0.0",
) -> None:
    from geozigzag.auto_recon_api import AutoReconManager, DEFAULT_AUTO_RECON_ROOT

    if not use_sim_time and host not in {"127.0.0.1", "localhost"}:
        raise ValueError("Hardware Studio requires --host 127.0.0.1")
    SemanticRequestHandler.auto_recon_manager = AutoReconManager(
        sessions_root=auto_recon_dir or DEFAULT_AUTO_RECON_ROOT,
        default_robot_ns=robot_ns,
        default_ros_domain_id=ros_domain_id,
        default_use_sim_time=use_sim_time,
        sim_setup_script=sim_setup_script,
    )
    if phase2_runs_dir is not None:
        SemanticRequestHandler.phase2_runs_dir = Path(phase2_runs_dir).expanduser()
    else:
        from geozigzag.phase2_web_api import DEFAULT_PHASE2_RUNS_DIR

        SemanticRequestHandler.phase2_runs_dir = DEFAULT_PHASE2_RUNS_DIR
    if phase2_bag_roots is not None:
        SemanticRequestHandler.phase2_bag_roots = [Path(root).expanduser() for root in phase2_bag_roots]
    else:
        from geozigzag.phase2_recordings import DEFAULT_PHASE2_BAG_ROOT

        SemanticRequestHandler.phase2_bag_roots = [DEFAULT_PHASE2_BAG_ROOT]
    from geozigzag.phase2_jobs import DEFAULT_PHASE2_JOBS_DIR, Phase2JobManager

    SemanticRequestHandler.phase2_job_manager = Phase2JobManager(
        recording_roots=SemanticRequestHandler.phase2_bag_roots,
        artifacts_root=SemanticRequestHandler.phase2_runs_dir,
        state_root=phase2_jobs_dir or DEFAULT_PHASE2_JOBS_DIR,
    )
    SemanticRequestHandler.elevation_model = build_elevation_model(
        terrain_world=terrain_world,
        dem_geotiff=dem_geotiff,
        default_real_dem=default_real_dem,
        dem_cache=dem_cache,
        dem_zoom=dem_zoom,
    )
    if catastro_enabled:
        from geozigzag.catastro import CatastroBuildingSource

        SemanticRequestHandler.catastro_source = CatastroBuildingSource(
            catastro_cache,
            cache_max_age_days=catastro_cache_days,
        )
    else:
        SemanticRequestHandler.catastro_source = None
    handler = partial(SemanticRequestHandler, directory=str(REPO_ROOT))
    last_error: OSError | None = None
    selected_port = port
    tries = max(1, int(max_port_tries)) if auto_port else 1
    for offset in range(tries):
        selected_port = port + offset
        try:
            server = ThreadingHTTPServer((host, selected_port), handler)
            break
        except OSError as exc:
            last_error = exc
            if exc.errno == 98 and auto_port:
                print(
                    f"Port {selected_port} is already in use; trying {selected_port + 1} ..."
                )
                continue
            raise
    else:
        raise OSError(
            f"Could not bind any port from {port} to {port + tries - 1}: {last_error}"
        )

    print("\nLocal server started.")
    print(f"Open: http://localhost:{selected_port}/web/index.html")
    print("Semantic endpoints: /api/osm/semantic and /api/catastro/buildings")
    if SemanticRequestHandler.elevation_model is not None:
        source = public_dem_provenance(SemanticRequestHandler.elevation_model)
        print(f"Real DEM enabled: {source.get('type', 'configured source')}.")
        print("Endpoints: /api/dem/status and /api/dem/grid")
    else:
        print(
            "DEM disabled explicitly. Terrain-aware A* will stop with a visible error."
        )
    print("Stop with Ctrl+C.\n")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nServer stopped.")
    finally:
        server.server_close()


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Run the GeoZigzag web application and local APIs."
    )
    parser.add_argument(
        "--port", type=int, default=8000, help="HTTP port (default: 8000)."
    )
    parser.add_argument(
        "--auto-port",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Try the next port when busy (default: enabled).",
    )
    parser.add_argument("--host", default="0.0.0.0", help="HTTP bind address.")
    parser.add_argument("--max-port-tries", type=int, default=20)
    source = parser.add_mutually_exclusive_group()
    source.add_argument(
        "--terrain-world",
        help="Directory containing metadata.json and raw dem/ Terrain-RGB tiles.",
    )
    source.add_argument(
        "--dem-geotiff",
        help="Single-band elevation GeoTIFF (requires requirements-dem.txt).",
    )
    source.add_argument(
        "--no-dem",
        action="store_true",
        help="Disable the default public Terrarium DEM.",
    )
    parser.add_argument("--dem-cache", default=str(DEFAULT_DEM_CACHE))
    parser.add_argument("--dem-zoom", type=int, default=15)
    parser.add_argument(
        "--no-catastro", action="store_true", help="Disable Spanish Cadastre buildings."
    )
    parser.add_argument("--catastro-cache", default=str(DEFAULT_CATASTRO_CACHE))
    parser.add_argument("--catastro-cache-days", type=float, default=7.0)
    parser.add_argument(
        "--phase2-runs-dir",
        default=None,
        help="Directory of Phase 2 field-survey artifacts (defaults to ~/.local/share/geozigzag/phase2/artifacts).",
    )
    parser.add_argument(
        "--phase2-bag-root",
        action="append",
        default=None,
        help="Allow a server-side rosbag directory for Phase 2 import; repeat to add roots.",
    )
    parser.add_argument(
        "--phase2-jobs-dir",
        default=None,
        help="Directory for web-initiated Phase 2 job metadata and logs (defaults to ~/.local/share/geozigzag/phase2/web_jobs).",
    )
    parser.add_argument(
        "--auto-recon-dir",
        default=None,
        help="Directory for Phase 3C automatic reconnaissance sessions (defaults to ~/.local/share/geozigzag/phase3c/sessions).",
    )
    parser.add_argument(
        "--robot-ns",
        default="/wildboar_sim",
        help="Default ROS 2 robot namespace for automatic reconnaissance (e.g. /wildboar_sim or /wildboar2).",
    )
    parser.add_argument(
        "--ros-domain-id",
        type=int,
        default=221,
        help="Default ROS_DOMAIN_ID for live robot probes, reconnaissance, and Nav2 GPS execution.",
    )
    parser.add_argument(
        "--use-sim-time",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Use simulated ROS clock (default: enabled; pass --no-use-sim-time on the real Jabalí robot).",
    )
    parser.add_argument(
        "--sim-setup-script",
        default=None,
        help="Optional ROS 2 workspace setup.bash to source before launching robot nodes.",
    )
    return parser


def main() -> None:
    args = build_parser().parse_args()
    serve(
        args.port,
        host=args.host,
        auto_port=args.auto_port,
        max_port_tries=args.max_port_tries,
        terrain_world=args.terrain_world,
        dem_geotiff=args.dem_geotiff,
        default_real_dem=not args.no_dem,
        dem_cache=args.dem_cache,
        dem_zoom=args.dem_zoom,
        catastro_enabled=not args.no_catastro,
        catastro_cache=args.catastro_cache,
        catastro_cache_days=args.catastro_cache_days,
        phase2_runs_dir=args.phase2_runs_dir,
        phase2_bag_roots=args.phase2_bag_root,
        phase2_jobs_dir=args.phase2_jobs_dir,
        auto_recon_dir=args.auto_recon_dir,
        robot_ns=args.robot_ns,
        ros_domain_id=args.ros_domain_id,
        use_sim_time=args.use_sim_time,
        sim_setup_script=args.sim_setup_script,
    )


if __name__ == "__main__":
    main()
