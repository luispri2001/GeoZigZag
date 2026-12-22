"""Conservative swept-motion validation for a rigid polygonal hull (synthetic exercise).

Conventions
-----------
* A pose is ``(x, y, yaw)`` with yaw in radians, counter-clockwise positive.
* ``hull`` is a polygon in the body frame; a pose maps body point ``p`` to
  ``R(yaw) @ p + (x, y)`` (rotation about the body-frame origin).
* Between consecutive poses the motion is a linear interpolation in x, y and a
  *shortest-arc* interpolation in yaw. When the yaw change is (numerically) exactly
  180 degrees both rotation directions are checked, since the direction is ambiguous.

Conservativeness (SE(2) swept bound)
------------------------------------
Let ``R`` be the largest distance of a hull vertex from the body origin. Moving from
pose A to pose B by ``(dx, dy, dtheta)`` displaces every hull point by at most

    bound = hypot(dx, dy) + R * |dtheta|

(translation plus chord <= arc). A segment is split into ``n = ceil(bound / step)``
sub-intervals, so every intermediate pose lies within ``bound / n / 2`` of a sampled
pose, for every hull point. Signed clearance is 1-Lipschitz in point displacement,
therefore ``clearance(sample) - bound / n / 2`` is a lower bound for the clearance of
every pose in the neighbourhood of that sample. The reported minimum clearance is the
minimum of these lower bounds, so it never over-estimates the true swept clearance.
A coarse ``step`` only makes the answer more pessimistic, never unsafe.

Signed clearance: positive = gap in metres, negative = penetration / outside.
The boundary term is the gap between hull and boundary edge while the hull is
contained, and a negative value once any part of the hull leaves the boundary.
A plant is a disc; its term is the hull-to-centre distance minus the radius.
"""

from __future__ import annotations

import math
from typing import Iterable, Sequence

import shapely
from shapely import affinity
from shapely.geometry import Point, Polygon

TWO_PI = 2.0 * math.pi
MAX_SAMPLES = 2_000_000
_HALF_TURN_TOL = 1e-9


def wrap_angle(angle: float) -> float:
    """Wrap an angle to [-pi, pi)."""
    return (angle + math.pi) % TWO_PI - math.pi


def se2_motion_bound(dx: float, dy: float, dtheta: float, radius: float) -> float:
    """Upper bound on how far any point within ``radius`` of the body origin moves."""
    return math.hypot(dx, dy) + radius * abs(dtheta)


def _finite(value: float, name: str) -> float:
    try:
        v = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name} must be a real number") from exc
    if not math.isfinite(v):
        raise ValueError(f"{name} must be finite")
    return v


def _polygon(points: Sequence[Sequence[float]], name: str) -> Polygon:
    try:
        coords = [(_finite(p[0], name), _finite(p[1], name)) for p in points]
    except (TypeError, IndexError) as exc:
        raise ValueError(f"{name} must be a list of (x, y) pairs") from exc
    if len(coords) < 3:
        raise ValueError(f"{name} needs at least 3 vertices")
    poly = Polygon(coords)
    if poly.is_empty or not poly.is_valid or poly.area <= 0.0:
        raise ValueError(f"{name} must be a valid polygon with positive area")
    return poly


def _poses(poses: Iterable[Sequence[float]]) -> list[tuple[float, float, float]]:
    out = []
    for i, p in enumerate(poses):
        try:
            if len(p) != 3:
                raise ValueError
        except TypeError as exc:
            raise ValueError(f"pose {i} must be (x, y, yaw)") from exc
        except ValueError as exc:
            raise ValueError(f"pose {i} must be (x, y, yaw)") from exc
        out.append((_finite(p[0], "pose x"), _finite(p[1], "pose y"), _finite(p[2], "pose yaw")))
    if not out:
        raise ValueError("poses must not be empty")
    return out


def _plants(plants: Iterable[Sequence]) -> list[tuple[str, float, float, float]]:
    out = []
    for p in plants:
        if len(p) != 4:
            raise ValueError("plant must be (id, x, y, radius)")
        radius = _finite(p[3], "plant radius")
        if radius < 0.0:
            raise ValueError("plant radius must be >= 0")
        out.append((str(p[0]), _finite(p[1], "plant x"), _finite(p[2], "plant y"), radius))
    return out


def _place(hull: Polygon, pose: Sequence[float]) -> Polygon:
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return affinity.affine_transform(hull, [c, -s, s, c, x, y])


def _boundary_clearance(world_hull: Polygon, boundary: Polygon) -> float:
    if boundary.covers(world_hull):
        return float(boundary.boundary.distance(world_hull))
    outside = world_hull.difference(boundary)
    depth = 1e-9  # always strictly negative when not contained
    if not outside.is_empty:
        dense = shapely.segmentize(outside, 0.01)
        coords = shapely.get_coordinates(dense)
        if len(coords):
            depth = max(depth, float(shapely.distance(shapely.points(coords), boundary).max()))
    return -depth


def _plant_clearance(world_hull: Polygon, x: float, y: float, radius: float) -> float:
    centre = Point(x, y)
    if world_hull.contains(centre):
        return -(float(centre.distance(world_hull.exterior)) + radius)
    return float(world_hull.distance(centre)) - radius


def _pose_terms(world_hull, boundary, plants):
    yield "boundary", _boundary_clearance(world_hull, boundary)
    for pid, x, y, r in plants:
        yield f"plant {pid}", _plant_clearance(world_hull, x, y, r)


def pose_clearance(pose, hull, boundary, plants) -> float:
    """Exact signed clearance of a single pose (minimum over boundary and plants)."""
    hull_poly = _polygon(hull, "hull")
    boundary_poly = _polygon(boundary, "boundary")
    world = _place(hull_poly, _poses([pose])[0])
    return min(v for _, v in _pose_terms(world, boundary_poly, _plants(plants)))


def _rotation_options(theta0: float, theta1: float) -> list[float]:
    delta = wrap_angle(theta1 - theta0)
    if abs(delta) >= math.pi - _HALF_TURN_TOL:
        # Direction ambiguous: check both ways round.
        return [delta, delta - math.copysign(TWO_PI, delta)]
    return [delta]


def validate(poses, hull, boundary, plants, margin, step=0.01) -> dict:
    """Conservatively validate a pose sequence.

    Returns ``{"accepted": bool, "minimum_clearance_m": float, "reasons": [str]}``.
    ``minimum_clearance_m`` is a lower bound on the true swept clearance (metres,
    negative if a violation is possible). The path is accepted only if that lower
    bound is >= ``margin`` for the boundary and for every plant.
    """
    margin = _finite(margin, "margin")
    if margin < 0.0:
        raise ValueError("margin must be >= 0")
    step = _finite(step, "step")
    if step <= 0.0:
        raise ValueError("step must be > 0")

    hull_poly = _polygon(hull, "hull")
    boundary_poly = _polygon(boundary, "boundary")
    plant_list = _plants(plants)
    pose_list = _poses(poses)

    radius = max(math.hypot(px, py) for px, py in hull_poly.exterior.coords)
    worst: dict[str, tuple[float, str]] = {}

    def evaluate(pose, slack: float, where: str) -> None:
        world = _place(hull_poly, pose)
        for key, value in _pose_terms(world, boundary_poly, plant_list):
            lower = value - slack
            if key not in worst or lower < worst[key][0]:
                worst[key] = (lower, where)

    if len(pose_list) == 1:
        evaluate(pose_list[0], 0.0, "pose 0")
    else:
        total = 0
        for i in range(len(pose_list) - 1):
            x0, y0, th0 = pose_list[i]
            x1, y1, th1 = pose_list[i + 1]
            for dtheta in _rotation_options(th0, th1):
                bound = se2_motion_bound(x1 - x0, y1 - y0, dtheta, radius)
                n = max(1, math.ceil(bound / step))
                total += n + 1
                if total > MAX_SAMPLES:
                    raise ValueError("too many samples; increase step or shorten the path")
                slack = bound / n / 2.0
                for k in range(n + 1):
                    t = k / n
                    pose = (x0 + t * (x1 - x0), y0 + t * (y1 - y0), th0 + t * dtheta)
                    evaluate(pose, slack, f"segment {i} t={t:.3f}")

    minimum = min(v[0] for v in worst.values())
    reasons = [
        f"{key}: conservative clearance {lower:.4f} m <= required margin {margin:.4f} m "
        f"({where})"
        for key, (lower, where) in sorted(worst.items())
        if lower <= margin
    ]
    return {
        "accepted": not reasons,
        "minimum_clearance_m": float(minimum),
        "reasons": reasons,
    }
