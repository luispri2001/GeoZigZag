# Phase 2 field survey to coverage planner contract

This document defines the current handoff from a field survey/perception module
to GeoZigZag's Python coverage planner and `POST /api/coverage` endpoint. It
describes the implemented contract; the planner does not estimate geometry
from images, GNSS observations, or rosbag data.

## Accepted request

The Python function is `geozigzag.robot_coverage.coverage_request(payload)`.
It accepts a JSON-compatible dictionary and returns a plan dictionary. The
HTTP endpoint accepts the same object as its JSON body. Unknown root keys are
rejected. The CLI also reads this object from its `--config` JSON file.

| Parameter | Required | Default | Meaning and validation |
| --- | --- | --- | --- |
| `vertices` | Yes | — | Field boundary as 3–500 `[latitude, longitude]` WGS84 points. Points must be finite and within latitude `[-85, 85]` and longitude `[-180, 180]`. The polygon must be valid, at least 1 m², and no more than 5,000 m in either local ENU bounding-box dimension. |
| `row_spacing_m` | No | `0.75` | Distance between adjacent navigation-lane centerlines, in metres. Must be finite and at least `0.1`. |
| `point_spacing_m` | No | `1.0` | Requested maximum distance between successive row waypoints, in metres. Must be finite and at least `0.1`; each row is divided into equal segments no longer than this value. Turn sampling has its own tighter limit. |
| `row_direction_deg` | No | `null` | Geographic bearing of the undirected row axis, in degrees clockwise from north. Any finite number is accepted and normalized modulo 180°. If omitted, the planner estimates it from the longest field edge; perception integrations should send their measured orientation. |
| `start_corner` | No | `"nw"` | One of `nw`, `ne`, `sw`, `se`. Selects the candidate traversal whose first row endpoint is nearest that ENU bounding-box corner. It may change route order, but not lane geometry. For a rotated field these names refer to ENU axes, not the Gazebo field-local axes. |
| `robot` | No | See below | Robot profile controlling the reference-point clearance and headland inset. Unknown profile keys are rejected. |
| `row_anchor` | No | `null` | WGS84 `[latitude, longitude]` point on the centerline of one measured navigable lane. It must also lie inside the planner's working polygon after clearance and headland insets. |
| `lane_count` | No | `null` | Integer from 1 to 2,000. Requires `row_anchor`. Generates exactly this many lane offsets, starting at the anchor and advancing by `row_spacing_m` in the positive-normal direction. The complete requested set must fit in the working area. |
| `crop_walls` | No | `[]` | Up to 500 surveyed wall-centerline polylines. Each has 2–500 WGS84 points and nonzero length. Used for collision rejection; the planner does not infer lane count or spacing from these lines. |

The `robot` object accepts these fields:

| Field | Default | Validation and meaning |
| --- | --- | --- |
| `kind` | `"differential"` | `differential`, `skid_steer`, or `ackermann`. Differential and skid-steer connections use stop/rotate/translate geometry; Ackermann uses forward-only Dubins candidates. |
| `clearance_m` | `0.4` | Finite value from `0.1` to `50` m. Radius of the circular clearance envelope around the planner reference point. For Ackermann, the reference is the rear axle; for other profiles it is the rotation center. |
| `headland_m` | `2.0` | Finite value from `0` to `500` m. Additional uniform inset from every field-polygon edge before row clipping. |
| `wheelbase_m` | `1.0` | Finite value from `0.1` to `30` m; used for the Ackermann minimum turn radius. |
| `max_steering_deg` | `35.0` | Finite value from `1` to `84` degrees; used for the Ackermann minimum turn radius. |

`row_spacing_m`, `point_spacing_m`, `clearance_m`, and `headland_m` are metres.
The request is two-dimensional: altitude is not accepted or used. Booleans are
not accepted as numbers or lane counts.

## Coordinate and orientation conventions

Public geometry uses WGS84 decimal degrees in **`[latitude, longitude]`**
order. GeoZigZag projects field-scale coordinates into a local equirectangular
ENU plane around the arithmetic mean of the field vertices:

```text
x = R cos(latitude0) (longitude - longitude0)
y = R              (latitude  - latitude0)
R = 6,378,137 m
```

Longitude and latitude differences in the formula are in radians. Local `x`
points east and `y` points north. The inverse transform is used for generated
waypoints and row paths. This is a local field approximation, not a general
map projection; the planner rejects fields with an extent over 5 km and input
latitudes outside ±85°. The Gazebo scenario uses the same Earth radius and
field-scale equirectangular convention. For a symmetric field whose configured
origin is its center, its transformed WGS84 corners have the same local origin
to numerical precision. Gazebo elevation is not passed to this planner.

`row_direction_deg = θ` is a compass bearing, clockwise from north. It defines
the row-axis unit vector in ENU as:

```text
u = (sin θ, cos θ)       # east, north
```

Thus `0°` means north/south rows, and `90°` means east/west rows. The route
waypoint `yaw` values are radians counter-clockwise from east in ENU; they are
not `row_direction_deg` values.

### Positive normal and lane order

The planner's positive normal is exactly:

```text
v = (cos θ, -sin θ)      # east, north
```

It is the row-axis direction rotated 90° clockwise (to the right). A point
`p = (x, y)` has normal offset `s = p·v`. With `row_anchor` and
`lane_count = N`, the nominal lanes are at offsets:

```text
s_i = s_anchor + i * row_spacing_m,    i = 0 .. N-1
```

The anchor is lane zero; each next lane is one spacing farther along `v`.
Choose the anchor as the first desired lane in this positive-normal sequence:
project all measured lane centerlines onto `v`, sort by increasing `s`, and
use a point on the smallest-offset centerline. If the anchor is taken from the
other end, `lane_count` advances out of the desired set and can create an
exterior lane or be rejected for leaving the working area. Crop-wall order in
the `crop_walls` array has no effect on this sequence.

Choose the anchor sample well inside the traversable part of that lane. A
point on the lane centerline that falls in the planner's headland inset is
still rejected because the anchor itself must be inside the working polygon.

For three parallel, equally spaced walls, the two interior lane centerlines
are between adjacent walls. With the Phase 2 baseline's rows along local +X,
Gazebo yaw is `0°`, so send planner `row_direction_deg: 90`. Its positive
normal points south. The first anchor is the northern interior lane at
field-local `y = +0.5 m`; the next lane is at `y = -0.5 m`. For the rotated
Gazebo variant with field yaw `+35°`, send
`row_direction_deg = (90 - 35) mod 180 = 55°`. The positive normal is then
right of the rotated row axis, and the same field-local `y = +0.5 m` lane is
the anchor.

The Gazebo yaw conversion for an arbitrary field heading `ψ` (degrees,
counter-clockwise from east) is:

```text
row_direction_deg = (90 - ψ) mod 180
```

This conversion applies when the measured navigation rows follow the Gazebo
field's local +X axis. For perception output, derive the geographic bearing
from the measured row direction and use the measured WGS84 lane point for the
anchor. Do not copy field-local metres into latitude/longitude fields.

The anchor is used to set the parallel grid phase. With no `lane_count`, the
planner extends that phase in both normal directions across the working area.
Without an anchor, the existing behavior centers the grid in the working
area. Even when a count is supplied, `start_corner` can reorder the traversal
for execution; consumers should identify lanes by their geometry, not assume
that `row_paths[0]` is always the anchor line.

## Crop-wall centerlines versus navigation lanes

`crop_walls` describes measured **crop-wall centerlines**: the lines through
the detected crop structures. A `row_anchor` describes a point on a
**navigable-lane centerline**: the path between crop walls. They are distinct
geometries. For equal, parallel walls, an interior lane can be initialized at
the midpoint of adjacent wall centerlines; with wall width, asymmetry, or
unequal spacing, perception should estimate the traversable corridor and
provide its actual centerline point. `row_spacing_m` is the distance between
navigable-lane centerlines, which equals wall-centerline spacing only for the
corresponding regular layout.

Three crop walls do not automatically mean two generated lanes. The caller
must provide the measured `row_anchor`, `row_spacing_m`, and `lane_count: 2`.
`crop_walls` only adds collision constraints. If they are omitted, the planner
cannot check a route against detected crop structures.

## Clearance, headlands, and wall collision checks

The current planner forms two inward offsets of the complete field polygon:

```text
allowed reference-point area = field.buffer(-clearance_m)
working row area              = field.buffer(-(clearance_m + headland_m))
```

Rows are clipped to the working area. Their endpoints therefore move inward
when either parameter grows. Headland connections must remain in the remaining
area between the allowed and working polygons. Differential and skid-steer
connections are straight stop/rotate/translate paths; Ackermann candidates
are forward-only Dubins paths. A connection that leaves the permitted area or
intersects a buffered crop wall is rejected, and no partial route is returned.

`headland_m` is a uniform inset on **all** polygon sides. It does not mean
"distance from crop-wall endpoints to the field edge", and it cannot describe
different headland widths along and across the rows. The Gazebo baseline has a
16 × 6 m field and physical 3 m end headlands only along the 16 m direction.
Setting `robot.headland_m` to 3 m with `clearance_m: 0.4` erodes all sides by
3.4 m, leaving no connected working area in a 6 m width. The reference fixture
therefore records the physical 3 m end headlands as scenario metadata and
uses a provisional `robot.headland_m: 2.0` planner inset. This keeps both
1 m-spaced lanes in the working area and places their endpoints beyond the
10 m wall ends so the direct connector is checked in the open headland. These
two headland values have different meanings; a future axis-specific inset or
explicit working polygon would be needed to represent the Gazebo headlands
exactly.

For the fixture, wall centerlines end at field-local `x = ±5 m`. With the
provisional clearance and planner inset, row endpoints are at about `x =
±5.6 m`; the wall-centerline buffers end at `|x| = 5.4 m`. The test verifies
that its headland connector stays beyond those finite wall endpoints.

The planner currently has no `wall_thickness_m`, covariance, or perception
uncertainty input. Each crop-wall centerline is an ideal zero-width polyline
buffered by `robot.clearance_m`; generated row segments and connections that
touch a buffer are rejected. When sending wall centerlines, configure
`clearance_m` to cover at least:

```text
complete robot/implement radius about the planner reference point
+ half the measured wall thickness
+ selected upper bounds for RTK, perception, and registration error
+ any additional operating safety margin
```

For the reference walls, half the 0.05 m thickness is 0.025 m. The approximate
0.35 m vehicle width only establishes a minimum lateral half-width of about
0.175 m; it does **not** establish the complete radius. Measure the complete
footprint relative to the differential rotation center (or Ackermann rear
axle) before choosing clearance. The fixture's `0.4 m` is illustrative and
must be replaced with that measured/configured value. This same clearance also
erodes the field boundary, so including wall thickness and uncertainty is
conservative there as well.

The wall check is not an obstacle-avoidance planner. It does not model actual
wall thickness, crop sway, uncertain endpoints, robot orientation-dependent
footprints, or localization covariance. The route generator supports one
straight, parallel row direction and uniform spacing; it does not follow
curved or independently angled lanes. It rejects a conflicting lane or
connection rather than finding a detour around a wall end. For the 0.75 m
narrow Gazebo corridor, the centerline geometry alone requires
`clearance_m < 0.375 m`; wall thickness, full robot footprint, and uncertainty
must all fit inside that bound. The tested `0.3 m` narrow-case setting is a
synthetic geometry assumption, not a validated Wildboar footprint value. If
the measured effective clearance does not fit, the planner should reject the
route.

## Reference Phase 2 fixture

[`configs/phase2_reference_scenario.json`](../../../configs/phase2_reference_scenario.json)
contains the requested baseline: 16 × 6 m field, three 10 m wall centerlines,
0.05 m physical wall thickness, 1 m spacing, two interior lanes, 3 m physical
end headlands, and approximately 0.35 m Wildboar width. Its
`planner_request` member is the complete, accepted planner request. The outer
`scenario_metadata` member records simulator facts that the current planner
schema cannot accept; send only `planner_request` to Python, CLI, or HTTP.

Wall thickness, Wildboar width, and physical end-headland width are not direct
API fields. The fixture's request explicitly supplies clearance and the
planner's uniform inset instead. Its 0.4 m clearance is a placeholder for
integration testing, not evidence that the measured Wildboar footprint is
safe. The fixture is aligned to the Gazebo baseline at origin
`[42.6, -5.57]`; the anchor is the first lane in positive-normal order.

## Minimal working Python example

This synthetic example uses the same existing WGS84 structures as the HTTP
API. It has three parallel walls and two interior lane centerlines. `xy_to_ll`
is used only to make the example compact; a perception module should provide
its measured WGS84 vertices, anchor, and wall polylines.

```python
from geozigzag.geometry import xy_to_ll
from geozigzag.robot import RobotProfile
from geozigzag.robot_coverage import coverage_request

origin = (42.0, -5.0)
to_wgs84 = lambda x, y: list(xy_to_ll(x, y, *origin))
payload = {
    "vertices": [to_wgs84(x, y) for x, y in
                 [(-3, 0), (5, 0), (5, 40), (-3, 40)]],
    "row_spacing_m": 1.0,
    "point_spacing_m": 1.0,
    "row_direction_deg": 0.0,
    "row_anchor": to_wgs84(0.5, 20),
    "lane_count": 2,
    "crop_walls": [
        [to_wgs84(x, 5), to_wgs84(x, 35)] for x in (0, 1, 2)
    ],
    "robot": {
        "kind": "differential",
        "clearance_m": 0.4,
        "headland_m": 2.0,
    },
}
plan = coverage_request(payload)
assert plan["rows"] == 2
```

## Minimal working HTTP example

Save this complete request object as `request.json` and post it to a running
GeoZigZag server. The values are the WGS84 expansion of the Python example.

```json
{
  "vertices": [
    [42.0, -5.000036264073],
    [42.0, -4.999939559878],
    [42.000359326114, -4.999939559878],
    [42.000359326114, -5.000036264073]
  ],
  "row_spacing_m": 1.0,
  "point_spacing_m": 1.0,
  "row_direction_deg": 0.0,
  "row_anchor": [42.000179663057, -4.999993955988],
  "lane_count": 2,
  "crop_walls": [
    [[42.000044915764, -5.0], [42.000314410349, -5.0]],
    [[42.000044915764, -4.999987911976], [42.000314410349, -4.999987911976]],
    [[42.000044915764, -4.999975823951], [42.000314410349, -4.999975823951]]
  ],
  "robot": {
    "kind": "differential",
    "clearance_m": 0.4,
    "headland_m": 2.0
  }
}
```

```sh
curl -sS -X POST http://127.0.0.1:8000/api/coverage \
  -H 'Content-Type: application/json' \
  --data-binary @request.json
```

The successful response is the plan object, including `waypoints`, `rows`,
`row_paths`, `headland_paths`, `maneuvers`, and `metrics`. The request fixture
can also be passed to `python -m geozigzag.coverage_cli --config request.json`.

## Validation and HTTP errors

The HTTP handler accepts `POST /api/coverage`, requires
`Content-Type: application/json`, and accepts a body from 1 to 128,000 bytes.
It returns:

| Status | Response |
| --- | --- |
| `200` | Generated plan JSON. |
| `400` | `{"error":"..."}` for malformed/unsupported JSON, invalid coordinates or parameters, an anchor outside the working polygon, a count beyond the working area, a lane/wall conflict, or a headland connection that cannot be checked safely. No partial plan is returned. |
| `404` | `{"error":"Unknown endpoint."}` for an unrecognized POST endpoint. |
| `500` | `{"error":"Coverage planning failed. Check the server log."}` for an unexpected server-side exception. |

Common planner checks include finite WGS84 pairs, field polygon validity and
size, row/waypoint spacing of at least 0.1 m, a finite row bearing, a valid
start corner and robot profile, and a valid lane count. `lane_count` requires
`row_anchor`; anchors must be within the working polygon. Crop walls must be
nonzero polylines of valid WGS84 points. The planner limits generated rows to
2,000 and route waypoints to 100,000. Python callers receive the corresponding
`ValueError` or `TypeError` instead of an HTTP response.

## Gazebo compatibility status and integration risks

The contract was checked against Agent 3's baseline, `rotated` (35° yaw), and
`narrow` (0.75 m spacing) scenario definitions and the pure-Python scenario
transform. Added unit tests reproduce those local field geometries without
launching ROS or Gazebo:

- Baseline `heading_deg: 0` maps to planner bearing `90°`; its lane anchor is
  the northern of the two interior lanes and lane count advances south.
- Rotated `heading_deg: 35` maps to planner bearing `55°`; field corners,
  walls, and anchor must all be transformed to WGS84 consistently.
- The 0.75 m variant aligns when the anchor is recentered at half spacing and
  the configured effective clearance is below 0.375 m. A 0.4 m clearance
  intersects a lane's wall buffer and is rejected.
- The physical 3 m end headlands cannot be copied directly to the planner's
  `headland_m`, because that parameter insets all sides. The reference fixture
  uses a documented 2 m planner inset; an exact anisotropic headland model is
  still missing.
- Crop walls are collision guards, not a route-around representation. Any
  headland turn that crosses a wall buffer is rejected; no detour is searched.

The scenario generator's `build_ground_truth` output was also converted into
planner requests and checked for `baseline`, `rotated`, and `narrow`; it
produced two lanes for each with the stated heading and clearance settings.
The Gazebo world and sensors were not launched, so this verifies the shared
configured geometry and coordinate transform, not live simulator behavior.

The perception agent should therefore provide the transformed field polygon,
measured global row bearing, first lane-center anchor in positive-normal
order, measured lane spacing/count, complete crop-wall centerline polylines,
and a footprint/uncertainty-derived `clearance_m`. It should treat a planner
400 response as a route infeasibility result and retain the error for
diagnostics rather than exporting a partial route.
