"""Offline Jabalí base_link collision envelope and signed plant gaps."""

import argparse
import hashlib
import itertools
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation
import shapely


def origin(node):
    m = np.eye(4)
    o = node.find("origin")
    if o is not None:
        m[:3, 3] = np.fromstring(o.get("xyz", "0 0 0"), sep=" ")
        m[:3, :3] = Rotation.from_euler(
            "xyz", np.fromstring(o.get("rpy", "0 0 0"), sep=" ")
        ).as_matrix()
    return m


def model(xml, share):
    root = ET.fromstring(xml)
    joints = {j.find("child").get("link"): j for j in root.findall("joint")}
    hashes = {}
    pieces = []
    parked = set()
    for link in root.findall("link"):
        for col in link.findall("collision"):
            g = col.find("geometry")[0]
            if g.tag == "mesh":
                import trimesh

                uri = g.get("filename")
                if not uri.startswith("package://wildboar_description/"):
                    raise ValueError(uri)
                path = share / uri.split("/", 3)[3]
                hashes[uri] = hashlib.sha256(path.read_bytes()).hexdigest()
                xyz = trimesh.load_mesh(path, process=False).vertices * np.fromstring(
                    g.get("scale", "1 1 1"), sep=" "
                )
            elif g.tag == "box":
                xyz = np.array(
                    list(itertools.product([-0.5, 0.5], repeat=3))
                ) * np.fromstring(g.get("size"), sep=" ")
            else:
                raise ValueError(g.tag)
            name = link.get("name")
            m = origin(col)
            wheel = None
            while name != "base_link":
                j = joints[name]
                if j.get("type") == "continuous":
                    axis = np.fromstring(j.find("axis").get("xyz"), sep=" ")
                    wheel = (m.copy(), axis / np.linalg.norm(axis))
                elif j.get("type") == "revolute":
                    parked.add(j.get("name"))
                elif j.get("type") != "fixed":
                    raise ValueError(j.get("type"))
                m = origin(j) @ m
                name = j.find("parent").get("link")
            if wheel:
                # Bound a full turn around the actual axle including off-axis tire vertices.
                rel, axis = wheel
                v = xyz @ rel[:3, :3].T + rel[:3, 3]
                along = v @ axis
                radius = np.linalg.norm(v - along[:, None] * axis, axis=1).max()
                axle = m @ np.linalg.inv(rel)
                direction = axle[:3, :3] @ axis
                ends = (
                    axle[:3, 3]
                    + np.array([along.min(), along.max()])[:, None] * direction
                )
                ext = radius * np.sqrt(np.maximum(0, 1 - direction**2))
                points = np.array(
                    list(
                        itertools.product(*(zip(ends.min(0) - ext, ends.max(0) + ext)))
                    )
                )
            else:
                points = xyz @ m[:3, :3].T + m[:3, 3]
            pieces.append(points[:, :2])
    xy = np.concatenate(pieces)
    hull = xy[ConvexHull(xy).vertices]
    return dict(
        frame="base_link",
        xy=hull.tolist(),
        extent_m=np.ptp(hull, axis=0).tolist(),
        collisions=len(pieces),
        parked=sorted(parked),
        urdf_sha256=hashlib.sha256(xml).hexdigest(),
        mesh_sha256=hashes,
    )


def gaps(poses, stems, radii, xy):
    """Minimum signed polygon/cylinder gap per pose. All positions share one metric frame."""
    poly = shapely.Polygon(xy)
    if not poly.is_valid or not poly.contains(shapely.Point(0, 0)) or not len(stems):
        raise ValueError("Invalid footprint or empty field")
    bound = np.linalg.norm(np.asarray(xy), axis=1).max()
    result = []
    indices = []
    for i in range(0, len(poses), 1000):
        p = poses[i : i + 1000]
        dx, dy = (stems[None, :, :] - p[:, None, :2]).transpose(2, 0, 1)
        center = np.hypot(dx, dy) - radii
        # The nearest center gap is an upper bound because the polygon contains the origin.
        a, b = np.where(center <= center.min(1)[:, None] + bound)
        c, s = np.cos(p[a, 2]), np.sin(p[a, 2])
        pts = shapely.points(c * dx[a, b] + s * dy[a, b], -s * dx[a, b] + c * dy[a, b])
        signed = shapely.distance(poly.exterior, pts) * np.where(
            shapely.contains(poly, pts), -1, 1
        )
        matrix = np.full_like(center, np.inf)
        matrix[a, b] = signed - radii[b]
        result.extend(matrix.min(1))
        indices.extend(matrix.argmin(1))
    return np.array(result), np.array(indices)


def truth(run, fp, start, end):
    root = ET.parse(run / "world/track.world")
    plants = [
        m for m in root.findall("world/model") if m.get("name").startswith("plant_")
    ]
    stems = np.array([list(map(float, m.findtext("pose").split()[:2])) for m in plants])
    radii = np.array(
        [float(m.findtext(".//collision/geometry/cylinder/radius")) for m in plants]
    )
    with (run / "world/poses.csv").open() as f:
        next(f)
        rows = f.readlines()
    if any(line.count(",") != 14 for line in rows[:-1]):
        raise ValueError("Incomplete interior truth sample")
    data = np.loadtxt(
        [r for r in rows if r.endswith("\n") and r.count(",") == 14],
        delimiter=",",
        usecols=(0, 1, 2, 4, 5, 6, 7),
    )
    data = data[(data[:, 0] >= start) & (data[:, 0] <= end)]
    if len(data) < 2 or not np.isfinite(data).all() or np.any(np.diff(data[:, 0]) <= 0):
        raise ValueError("Missing or invalid truth interval")
    yaw = Rotation.from_quat(data[:, 3:]).as_euler("xyz")[:, 2]
    poses = np.column_stack((data[:, 1:3], yaw))
    gap, index = gaps(poses, stems, radii, fp["xy"])
    k = gap.argmin()
    return np.column_stack((data[:, 0], poses, gap, index)), dict(
        min_gap_m=float(gap[k]),
        stamp_ns=int(data[k, 0]),
        plant=plants[index[k]].get("name"),
        max_gap_ms=float(np.diff(data[:, 0]).max() / 1e6),
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("urdf", type=Path)
    parser.add_argument("share", type=Path)
    parser.add_argument("--archive", type=Path)
    args = parser.parse_args()
    fp = model(args.urdf.read_bytes(), args.share)
    if args.archive:
        fp["archived"] = {}
        for case in ["E03_irreg3_v6_t0", "E10_unseen_5row_irreg"]:
            run = args.archive / "e2e" / case
            dec = json.loads(
                next(run.glob("studio_sessions/*/recon/decision.json")).read_text()
            )
            fp["archived"][case] = truth(
                run, fp, (dec["history"][-1]["stamp_s"] + 1) * 1e9, np.inf
            )[1]
    print(json.dumps(fp, indent=2, allow_nan=False))
