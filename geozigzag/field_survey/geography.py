"""Local ENU and WGS84 conversion helpers for field-scale estimates."""

from __future__ import annotations

import math

from ..geometry import ll_to_xy, xy_to_ll
from .models import Point2, PointLL


def _finite_pair(point, name):
    if (
        not isinstance(point, (tuple, list))
        or len(point) != 2
        or any(
            isinstance(value, bool)
            or not isinstance(value, (int, float))
            or not math.isfinite(value)
            for value in point
        )
    ):
        raise ValueError(f"{name} must be a pair of finite numbers.")
    return float(point[0]), float(point[1])


def _valid_origin(origin_wgs84: PointLL) -> PointLL:
    latitude, longitude = _finite_pair(origin_wgs84, "WGS84 origin")
    if not -85.0 <= latitude <= 85.0 or not -180.0 <= longitude <= 180.0:
        raise ValueError("WGS84 origin is out of range.")
    return latitude, longitude


def enu_to_wgs84(point_enu_m: Point2, origin_wgs84: PointLL) -> PointLL:
    """Convert local east/north metres to the project's `[lat, lon]` order."""
    east_m, north_m = _finite_pair(point_enu_m, "ENU point")
    origin_lat, origin_lon = _valid_origin(origin_wgs84)
    return xy_to_ll(east_m, north_m, origin_lat, origin_lon)


def wgs84_to_enu(point_wgs84: PointLL, origin_wgs84: PointLL) -> Point2:
    """Convert a WGS84 `[lat, lon]` point into local east/north metres."""
    latitude, longitude = _finite_pair(point_wgs84, "WGS84 point")
    if not -85.0 <= latitude <= 85.0 or not -180.0 <= longitude <= 180.0:
        raise ValueError("WGS84 point is out of range.")
    origin_lat, origin_lon = _valid_origin(origin_wgs84)
    return ll_to_xy(latitude, longitude, origin_lat, origin_lon)


def row_basis(row_direction_deg: float) -> tuple[Point2, Point2]:
    """Return planner-aligned along-row and positive-normal unit vectors."""
    if (
        isinstance(row_direction_deg, bool)
        or not isinstance(row_direction_deg, (int, float))
        or not math.isfinite(row_direction_deg)
    ):
        raise ValueError("Row direction must be finite.")
    theta = math.radians(row_direction_deg % 180.0)
    return (math.sin(theta), math.cos(theta)), (math.cos(theta), -math.sin(theta))


def point_from_row_coordinates(
    longitudinal_m: float,
    normal_offset_m: float,
    row_direction_deg: float,
) -> Point2:
    """Map along-row and signed-normal coordinates into local ENU."""
    if any(
        isinstance(value, bool)
        or not isinstance(value, (int, float))
        or not math.isfinite(value)
        for value in (longitudinal_m, normal_offset_m)
    ):
        raise ValueError("Row coordinates must be finite.")
    along, normal = row_basis(row_direction_deg)
    return (
        longitudinal_m * along[0] + normal_offset_m * normal[0],
        longitudinal_m * along[1] + normal_offset_m * normal[1],
    )
