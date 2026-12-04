"""Local geospatial geometry used by GeoZigzag.

Coordinates at public boundaries are ``(latitude, longitude)`` in WGS84.
Planar coordinates are local ENU: x points east and y points north. The
local equirectangular conversion uses WGS84 curvature radii at its origin.
"""

from __future__ import annotations

import math
from typing import Iterable

EARTH_RADIUS_M = 6_378_137.0
WGS84_SEMI_MAJOR_M = 6_378_137.0
WGS84_FLATTENING = 1.0 / 298.257223563
WGS84_ECCENTRICITY_SQUARED = WGS84_FLATTENING * (2.0 - WGS84_FLATTENING)
PointLL = tuple[float, float]
PointXY = tuple[float, float]


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def local_origin(points: Iterable[PointLL]) -> PointLL:
    values = list(points)
    if not values:
        raise ValueError("At least one coordinate is required.")
    return (
        sum(point[0] for point in values) / len(values),
        sum(point[1] for point in values) / len(values),
    )


def _curvature_radii(latitude_deg: float) -> tuple[float, float]:
    latitude = math.radians(latitude_deg)
    denominator = math.sqrt(
        1.0 - WGS84_ECCENTRICITY_SQUARED * math.sin(latitude) ** 2
    )
    prime_vertical = WGS84_SEMI_MAJOR_M / denominator
    meridional = (
        WGS84_SEMI_MAJOR_M
        * (1.0 - WGS84_ECCENTRICITY_SQUARED)
        / denominator**3
    )
    return prime_vertical, meridional


def ll_to_xy(lat: float, lon: float, origin_lat: float, origin_lon: float) -> PointXY:
    scale = math.cos(math.radians(origin_lat))
    if abs(scale) < 1e-12:
        raise ValueError("The local projection is undefined at the poles.")
    prime_vertical, meridional = _curvature_radii(origin_lat)
    x = math.radians(lon - origin_lon) * prime_vertical * scale
    y = math.radians(lat - origin_lat) * meridional
    return x, y


def xy_to_ll(x: float, y: float, origin_lat: float, origin_lon: float) -> PointLL:
    scale = math.cos(math.radians(origin_lat))
    if abs(scale) < 1e-12:
        raise ValueError("The local projection is undefined at the poles.")
    prime_vertical, meridional = _curvature_radii(origin_lat)
    return (
        origin_lat + math.degrees(y / meridional),
        origin_lon + math.degrees(x / (prime_vertical * scale)),
    )


def yaw_to_quaternion(yaw: float) -> tuple[float, float, float, float]:
    half = yaw / 2.0
    return 0.0, 0.0, math.sin(half), math.cos(half)
