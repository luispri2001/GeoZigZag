#!/usr/bin/env python3
"""Build a short pilot with configured row axis and RGB-D-derived start/spacing."""
import argparse
import hashlib
import json
import math
import statistics
import sys
from pathlib import Path

from shapely.geometry import LineString, Polygon

PROJECT_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(PROJECT_ROOT))
DEFAULT_CONFIG = PROJECT_ROOT / 'configs/phase2_nominal_mvp.json'
NEUTRAL_ORIGIN_WGS84 = (42.6, -5.57)


def sha256(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()


def axial_error_deg(angle, reference):
    return abs((float(angle) - reference + 90.0) % 180.0 - 90.0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=DEFAULT_CONFIG)
    parser.add_argument('--frame-processing', type=Path, required=True)
    parser.add_argument('--bag-db3', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--task-id', default=None)
    args = parser.parse_args()
    config = json.loads(args.config.read_text(encoding='utf-8'))
    task_id = args.task_id or config.get("task_id") or "GZP2-P2-PIPELINE-MVP-001"
    source_config = config['source']
    reconstruction = config['reconstruction']
    planner_config = config['planner']
    FRAME_JSON = args.frame_processing.expanduser().resolve()
    BAG_DB3 = args.bag_db3.expanduser().resolve()
    OUT = args.out.expanduser().resolve()
    OUT.mkdir(parents=True, exist_ok=False)
    actual_bag_sha = sha256(BAG_DB3)
    expected_bag_sha = source_config.get('expected_db3_sha256')
    if expected_bag_sha and actual_bag_sha != expected_bag_sha:
        raise SystemExit(f'Selected rosbag hash mismatch: {actual_bag_sha}')
    actual_frame_sha = sha256(FRAME_JSON)
    expected_frame_sha = reconstruction.get('expected_frame_processing_sha256')
    if expected_frame_sha and actual_frame_sha != expected_frame_sha:
        raise SystemExit(f'Frame-processing ledger hash mismatch: {actual_frame_sha}')
    frame_data = json.loads(FRAME_JSON.read_text(encoding='utf-8'))
    ROW_DIRECTION_ASSUMED_DEG = float(reconstruction['row_direction_deg'])
    ANGLE_TOLERANCE_DEG = float(reconstruction.get('orientation_tolerance_deg', 2.5))
    OFFSET_CLUSTER_GAP_M = float(reconstruction.get('offset_cluster_gap_m', 0.30))
    MIN_MODE_OBSERVATIONS = int(reconstruction.get('minimum_observations_per_wall', 50))
    from geozigzag.phase2_pipeline import derive_pilot_geometry
    geometry = derive_pilot_geometry(
        frame_data,
        row_direction_deg=ROW_DIRECTION_ASSUMED_DEG,
        orientation_tolerance_deg=ANGLE_TOLERANCE_DEG,
        offset_cluster_gap_m=OFFSET_CLUSTER_GAP_M,
        minimum_observations_per_wall=MIN_MODE_OBSERVATIONS,
        maximum_pilot_distance_m=float(reconstruction.get('maximum_pilot_distance_m', 0.80)),
        support_margin_m=float(reconstruction.get('support_margin_m', 0.10)),
        endpoint_group_gap_m=float(reconstruction.get('endpoint_group_gap_m', 0.10)),
    )
    records = [
        record for record in frame_data['observation_records']
        if axial_error_deg(record['direction_deg_local_odom'], ROW_DIRECTION_ASSUMED_DEG)
        <= ANGLE_TOLERANCE_DEG
    ]
    wall_modes = geometry['wall_modes']
    spacings = geometry['spacing_samples_m']
    spacing_m = geometry['row_spacing_m']
    start_s = geometry['row_start_s_m']
    start_mad = geometry['start_mad_m']
    endpoint_sigma = geometry['start_uncertainty_median_1sigma_m']
    start_group = geometry['start_evidence']
    support_low, support_high = geometry['common_observed_support_s_m']
    pilot_length_m = geometry['pilot_distance_m']
    route_high_s = start_s + pilot_length_m
    lane_offsets = geometry['lane_offsets_m']
    lane_count = int(planner_config.get('lane_count', 2))
    if lane_count != 2 or lane_count > len(lane_offsets):
        raise SystemExit('The current controller contract requires two detected navigation lanes.')
    theta = math.radians(ROW_DIRECTION_ASSUMED_DEG)
    along = (math.sin(theta), math.cos(theta))
    normal = (math.cos(theta), -math.sin(theta))

    def project(xy, axis):
        return float(xy[0]) * axis[0] + float(xy[1]) * axis[1]

    # The first bag Odom pose is a measured entry state, not simulator truth.
    start_pose = None
    odom_topic = config.get('topics', {}).get('odom', '/wildboar_sim/odom')
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(BAG_DB3.parent), storage_id='sqlite3'),
        rosbag2_py.ConverterOptions(input_serialization_format='cdr', output_serialization_format='cdr'),
    )
    types = {x.name: x.type for x in reader.get_all_topics_and_types()}
    msg_type = get_message(types[odom_topic])
    while reader.has_next():
        topic, serialized, bag_stamp = reader.read_next()
        if topic != odom_topic:
            continue
        msg = deserialize_message(serialized, msg_type)
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        start_pose = {
            'x_m': float(p.x), 'y_m': float(p.y), 'yaw_rad': float(yaw),
            'odom_header_stamp_ns': int(msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec),
            'bag_timestamp_ns': int(bag_stamp),
        }
        break
    if start_pose is None:
        raise SystemExit('No Odom entry pose in selected bag.')
    robot_start_s = project((start_pose['x_m'], start_pose['y_m']), along)
    robot_start_offset = project((start_pose['x_m'], start_pose['y_m']), normal)

    clearance_m = float(planner_config['clearance_m'])
    headland_m = float(planner_config['headland_m'])
    lateral_margin_m = float(planner_config['lateral_field_margin_m'])
    point_spacing_m = float(planner_config['point_spacing_m'])
    wall_lines_metric = []
    for wall in wall_modes:
        lo, hi = wall['robust_observed_s_interval_m']
        offset = wall['offset_m']
        wall_lines_metric.append([
            [lo * along[0] + offset * normal[0], lo * along[1] + offset * normal[1]],
            [hi * along[0] + offset * normal[0], hi * along[1] + offset * normal[1]],
        ])

    # Planner rows must begin at the detected physical wall start. The
    # headland margin is outside that working interval.
    work_s_low = start_s
    work_s_high = route_high_s
    field_s_low = work_s_low - (clearance_m + headland_m)
    field_s_high = work_s_high + (clearance_m + headland_m)
    field_offset_low = min(w['offset_m'] for w in wall_modes) - lateral_margin_m
    # Include the measured bag-entry pose in the planner envelope with robot
    # clearance. This lateral extension is data-derived from the bag pose;
    # it is not a surveyed field boundary.
    entry_lateral_reserve_m = float(planner_config.get('entry_lateral_reserve_m', 0.05))
    field_offset_high = max(
        max(w['offset_m'] for w in wall_modes) + lateral_margin_m,
        robot_start_offset + clearance_m + entry_lateral_reserve_m,
    )

    from geozigzag.geometry import ll_to_xy, xy_to_ll
    from geozigzag.robot_coverage import coverage_request

    def local(s, offset):
        return (s * along[0] + offset * normal[0], s * along[1] + offset * normal[1])

    def geo(s, offset):
        return list(xy_to_ll(*local(s, offset), *NEUTRAL_ORIGIN_WGS84))

    request = {
        'vertices': [
            geo(field_s_low, field_offset_low), geo(field_s_high, field_offset_low),
            geo(field_s_high, field_offset_high), geo(field_s_low, field_offset_high),
        ],
        'row_spacing_m': spacing_m,
        'point_spacing_m': point_spacing_m,
        'row_direction_deg': ROW_DIRECTION_ASSUMED_DEG,
        'start_corner': planner_config.get('start_corner', 'se'),
        'crop_walls': [
            [list(xy_to_ll(*a, *NEUTRAL_ORIGIN_WGS84)), list(xy_to_ll(*b, *NEUTRAL_ORIGIN_WGS84))]
            for a, b in wall_lines_metric
        ],
        'robot': {
            'kind': planner_config.get('robot_kind', 'differential'),
            'clearance_m': clearance_m,
            'headland_m': headland_m,
            'wheelbase_m': float(planner_config.get('wheelbase_m', 1.0)),
            'max_steering_deg': float(planner_config.get('max_steering_deg', 35.0)),
        },
    }
    if lane_count != 2:
        raise SystemExit('The nominal simulation mission currently supports exactly two detected lanes.')
    first_lane_index = min(
        range(lane_count),
        key=lambda i: abs(lane_offsets[i] - robot_start_offset),
    )
    second_lane_index = 1 - first_lane_index

    # Ask the existing planner for each observed lane independently. This
    # preserves planner-generated row geometry while avoiding its inter-row
    # turn across short, observed wall endpoints. The checked connector below
    # is placed in the clear headland before those endpoints.
    planner_requests = []
    planner_responses = []
    lane_points = {}
    for lane_index in range(lane_count):
        lane_request = dict(request)
        lane_request['row_anchor'] = geo(start_s, lane_offsets[lane_index])
        lane_request['lane_count'] = 1
        lane_response = coverage_request(lane_request)
        if len(lane_response.get('row_paths', [])) != 1:
            raise SystemExit(f'Planner did not return one path for observed lane {lane_index}.')
        points = [
            tuple(ll_to_xy(float(p[0]), float(p[1]), *NEUTRAL_ORIGIN_WGS84))
            for p in lane_response['row_paths'][0]
        ]
        if len(points) < 2:
            raise SystemExit(f'Planner row path {lane_index} has fewer than two endpoints.')
        points.sort(key=lambda point: project(point, along))
        low_point, high_point = points[0], points[-1]
        low_s, high_s = project(low_point, along), project(high_point, along)
        low_offset = project(low_point, normal)
        high_offset = project(high_point, normal)
        if abs(low_s - start_s) > 0.02 or abs(high_s - route_high_s) > 0.02:
            raise SystemExit(
                f'Planner lane {lane_index} limits do not match detected start/pilot end: '
                f'[{low_s:.3f}, {high_s:.3f}] vs [{start_s:.3f}, {route_high_s:.3f}].'
            )
        if max(abs(low_offset - lane_offsets[lane_index]), abs(high_offset - lane_offsets[lane_index])) > 0.02:
            raise SystemExit(f'Planner lane {lane_index} offset does not match the RGB-D-derived lane center.')
        lane_points[lane_index] = {'low': low_point, 'high': high_point, 'samples': points}
        planner_requests.append(lane_request)
        planner_responses.append(lane_response)

    first_lane = lane_points[first_lane_index]
    second_lane = lane_points[second_lane_index]
    row0_low = first_lane['low']
    row0_high = first_lane['high']
    row1_low = second_lane['low']
    row1_high = second_lane['high']

    # Combined archival response: each lane is a real planner result; the
    # mission connection is separately checked against observed crop walls.
    response = {
        'rows': lane_count,
        'row_paths': [
            [[float(p[0]), float(p[1])] for p in response_lane['row_paths'][0]]
            for response_lane in planner_responses
        ],
        'lane_responses': planner_responses,
        'message': 'Generated two independent planner row paths; checked headland connection is in the mission route.',
    }

    def yaw_of(vector): return math.atan2(vector[1], vector[0])
    lateral_yaw = yaw_of((-normal[0], -normal[1]))
    row_yaw = yaw_of(along)
    reverse_yaw = yaw_of((-along[0], -along[1]))
    route_points = []
    def add(x, y, yaw, action, phase, provenance):
        route_points.append({
            'sequence': len(route_points), 'x_m': float(x), 'y_m': float(y),
            'yaw_rad': float(yaw), 'action': action, 'phase': phase,
            'provenance': provenance,
        })
    def rotate(x, y, yaw, phase, provenance):
        if route_points and math.dist((route_points[-1]['x_m'], route_points[-1]['y_m']), (x, y)) > 1e-8:
            raise ValueError('Rotation waypoint must be colocated with the previous pose.')
        add(x, y, yaw, 'rotate', phase, provenance)
    def drive_segment(a, b, yaw, phase, provenance):
        length = math.dist(a, b)
        steps = max(1, math.ceil(length / point_spacing_m))
        for i in range(1, steps + 1):
            f = i / steps
            add(a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]), yaw,
                'drive', phase, provenance)

    p0 = (start_pose['x_m'], start_pose['y_m'])
    approach_reserve_m = float(planner_config.get('approach_reserve_m', 0.05))
    earliest_wall_start_s = min(w['robust_observed_s_interval_m'][0] for w in wall_modes)
    approach_s = earliest_wall_start_s - clearance_m - approach_reserve_m
    if not robot_start_s < approach_s < start_s:
        raise SystemExit(
            f'No verified approach station before observed wall endpoints: '
            f'robot_s={robot_start_s:.3f}, approach_s={approach_s:.3f}, '
            f'start_s={start_s:.3f}.'
        )
    approach_lane0 = local(approach_s, lane_offsets[first_lane_index])
    approach_lane1_index = 1 - first_lane_index
    if not 0 <= approach_lane1_index < len(lane_offsets):
        raise SystemExit('Two-lane pilot does not have a second measured lane center.')
    approach_lane1 = local(approach_s, lane_offsets[approach_lane1_index])
    first_entry_yaw = yaw_of((approach_lane0[0] - p0[0], approach_lane0[1] - p0[1]))
    rotate(*p0, first_entry_yaw, 'entry_connector', 'measured_bag_initial_odom_pose')
    drive_segment(p0, approach_lane0, first_entry_yaw, 'entry_connector', 'measured_initial_pose_to_open_headland_approach')
    approach_route_index = len(route_points) - 1
    rotate(*approach_lane0, row_yaw, 'entry_connector', 'align_with_detected_row_axis')
    drive_segment(approach_lane0, row0_low, row_yaw, 'entry_connector', 'approach_detected_row_start_along_lane_center')
    rotate(*row0_low, row_yaw, 'row', 'first_lane_outbound')
    drive_segment(row0_low, row0_high, row_yaw, 'row', 'first_lane_outbound')
    rotate(*row0_high, reverse_yaw, 'row', 'first_lane_return')
    drive_segment(row0_high, row0_low, reverse_yaw, 'row', 'first_lane_return')
    drive_segment(row0_low, approach_lane0, reverse_yaw, 'entry_connector', 'return_to_open_headland_before_inter_lane_change')
    rotate(*approach_lane0, lateral_yaw, 'headland', 'change_lanes_before_observed_wall_endpoints')
    drive_segment(approach_lane0, approach_lane1, lateral_yaw, 'headland', 'planner_lane_change_in_open_headland')
    rotate(*approach_lane1, row_yaw, 'entry_connector', 'align_with_second_row')
    drive_segment(approach_lane1, row1_low, row_yaw, 'entry_connector', 'approach_second_detected_row_start_along_lane_center')
    drive_segment(row1_low, row1_high, row_yaw, 'row', 'second_lane_outbound')

    route_line = LineString([(w['x_m'], w['y_m']) for w in route_points])
    working_route_line = LineString([
        (w['x_m'], w['y_m']) for w in route_points[approach_route_index:]
    ])
    entry_points = route_points[:approach_route_index + 1]
    entry_station_samples = [
        project((w['x_m'], w['y_m']), along) for w in entry_points
    ]
    if max(entry_station_samples) > approach_s + 1e-6:
        raise SystemExit('Initial entry corridor advances beyond the verified open-headland approach station.')
    crop_lines = [
        LineString([
            ll_to_xy(float(p[0]), float(p[1]), *NEUTRAL_ORIGIN_WGS84)
            for p in wall
        ])
        for wall in request['crop_walls']
    ]
    wall_clearances = [float(route_line.distance(line)) for line in crop_lines]
    if min(wall_clearances) + 1e-6 < clearance_m:
        raise SystemExit(f'Entry-inclusive route violates crop-wall clearance: {wall_clearances}')
    field_xy = [ll_to_xy(float(p[0]), float(p[1]), *NEUTRAL_ORIGIN_WGS84) for p in request['vertices']]
    allowed = Polygon(field_xy).buffer(-clearance_m)
    if not allowed.covers(working_route_line):
        raise SystemExit('Row and headland route leaves the planner allowed field envelope after the entry approach.')
    route_length_m = sum(
        math.dist((a['x_m'], a['y_m']), (b['x_m'], b['y_m']))
        for a, b in zip(route_points, route_points[1:])
    )

    model = {
        'task_id': task_id,
        'classification': 'pilot geometry from RGB-D/odom observations with configured row-axis assumption',
        'status': 'provisional_candidate_not_execution_authorized',
        'source': {
            'bag_db3': str(BAG_DB3), 'bag_sha256': actual_bag_sha,
            'frame_processing_json': str(FRAME_JSON), 'frame_processing_sha256': actual_frame_sha,
            'coordinate_frame': 'odom', 'units': 'm',
        },
        'assumptions': {
            'row_direction_deg_local_odom': ROW_DIRECTION_ASSUMED_DEG,
            'row_direction_source': reconstruction.get(
                'row_direction_source',
                'configured local-odom axis used to select the observation family; not inferred by this estimator',
            ),
            'lane_count': lane_count,
            'robot_kind': planner_config.get('robot_kind', 'differential'), 'robot_clearance_m': clearance_m,
            'uniform_headland_m': headland_m, 'lateral_field_margin_m': lateral_margin_m,
            'entry_lateral_reserve_m': entry_lateral_reserve_m,
            'pilot_distance_after_detected_start_m': pilot_length_m,
            'waypoint_spacing_m': point_spacing_m,
        },
        'parameter_provenance': {
            **geometry['provenance'],
            'lane_count': {
                'value': lane_count, 'status': 'configured',
                'source': 'configuration.planner.lane_count',
            },
            'clearance_m': {
                'value': clearance_m, 'status': 'configured',
                'source': 'configuration.planner.clearance_m',
            },
            'headland_m': {
                'value': headland_m, 'status': 'configured',
                'source': 'configuration.planner.headland_m',
            },
            'lateral_field_margin_m': {
                'value': lateral_margin_m, 'status': 'configured',
                'source': 'configuration.planner.lateral_field_margin_m',
            },
            'waypoint_spacing_m': {
                'value': point_spacing_m, 'status': 'configured',
                'source': 'configuration.planner.point_spacing_m',
            },
            'robot_kind': {
                'value': planner_config.get('robot_kind', 'differential'),
                'status': 'configured', 'source': 'configuration.planner.robot_kind',
            },
        },
        'data_derived': {
            'median_observed_heading_near_assumption_deg': statistics.median(float(r['direction_deg_local_odom']) for r in records),
            'orientation_tolerance_deg': ANGLE_TOLERANCE_DEG,
            'wall_modes': wall_modes,
            'adjacent_wall_spacing_samples_m': spacings,
            'row_spacing_mean_m': spacing_m,
            'row_spacing_residual_rms_m': math.sqrt(sum((x - spacing_m) ** 2 for x in spacings) / len(spacings)),
            'start_s_odom_m': start_s,
            'start_offset_m': statistics.median(x['offset_m'] for x in start_group),
            'start_mad_m': start_mad,
            'start_uncertainty_median_1sigma_m': endpoint_sigma,
            'start_view_count': len({x['timestamp_ns'] for x in start_group}),
            'start_wall_mode_index': start_group[0]['wall_mode_index'],
            'start_evidence': start_group,
            'common_observed_support_s_m': [support_low, support_high],
            'common_observed_support_length_m': support_high - support_low,
            'available_support_after_detected_start_m': support_high - start_s,
        },
        'planner_request_assumptions': {
            'initial_odom_pose_measured_from_bag': start_pose,
            'planner_entry_station_s_m': robot_start_s,
            'planner_detected_row_start_s_m': start_s,
            'planner_open_headland_approach_station_s_m': approach_s,
            'planner_open_headland_approach_margin_before_wall_start_m': earliest_wall_start_s - approach_s,
            'planner_lane_zero_normal_offset_m': lane_offsets[0],
            'planner_lane_one_normal_offset_m': lane_offsets[1] if len(lane_offsets) > 1 else None,
            'planner_first_lane_index': first_lane_index,
            'open_headland_before_observed_start_m': start_s - robot_start_s,
            'ground_truth_file_loaded_by_this_builder': False,
            'axis_assumption_informed_by_prior_ground_truth_context': bool(
                reconstruction.get('axis_informed_by_prior_ground_truth_context', False)
            ),
            'candidate_is_ground_truth_blind': not bool(
                reconstruction.get('axis_informed_by_prior_ground_truth_context', False)
            ),
        },
    }
    route_data = {
        'task_id': task_id,
        'status': 'provisional_entry_inclusive_route_not_execution_authorized',
        'frame_id': 'odom',
        'units': {'position': 'm', 'yaw': 'rad'},
        'row_count': len(response['row_paths']),
        'route_length_m': route_length_m,
        'waypoints': route_points,
        'row_spacing_m': spacing_m,
        'data_derived_start_s_m': start_s,
        'planned_row_start_s_m': start_s,
        'planned_row_end_s_m': route_high_s,
        'open_headland_approach_station_s_m': approach_s,
        'assumptions': model['assumptions'],
        'data_derived': model['data_derived'],
        'parameter_provenance': model['parameter_provenance'],
        'wall_clearances_m': wall_clearances,
        'minimum_wall_clearance_m': min(wall_clearances),
        'working_route_within_planner_envelope': allowed.covers(working_route_line),
        'initial_entry_max_station_s_m': max(entry_station_samples),
        'initial_entry_station_limit_s_m': approach_s,
        'initial_entry_corridor': {
            'from_measured_bag_pose_to_open_headland_approach': True,
            'entirely_inside_planner_field_polygon': False,
            'maximum_station_s_m': max(entry_station_samples),
            'wall_start_station_s_minus_clearance_and_reserve_m': approach_s,
            'verification_scope': 'station limit and distance to observed crop-wall segments only; free-space outside the planner polygon requires separate post-freeze simulator feasibility evaluation',
        },
        'execution_gate': {
            'independent_review_required': True,
            'ground_truth_feasibility_check_required_after_freeze': True,
            'open_headland_verified': False,
            'gazebo_started_or_moved': False,
            'execution_authorized': False,
        },
    }

    (OUT / 'pilot_geometry_assumed_axis.json').write_text(json.dumps(model, indent=2, sort_keys=True) + '\n')
    request_manifest = {
        'task_id': task_id,
        'shared_field_and_robot_settings': request,
        'requested_lane_count': lane_count,
        'lane_requests': planner_requests,
        'note': 'One lane per planner call so the planner does not invent an inter-row turn through observed short wall endpoints. The assembled connector is separately clearance-checked.',
    }
    (OUT / 'planner_request.json').write_text(json.dumps(request_manifest, indent=2, sort_keys=True) + '\n')
    (OUT / 'planner_response.json').write_text(json.dumps(response, indent=2, sort_keys=True) + '\n')
    (OUT / 'route_with_entry_candidate.json').write_text(json.dumps(route_data, indent=2, sort_keys=True) + '\n')
    print(json.dumps({
        'status': route_data['status'],
        'axis_assumption_deg': ROW_DIRECTION_ASSUMED_DEG,
        'data_observed_heading_median_deg': model['data_derived']['median_observed_heading_near_assumption_deg'],
        'line_modes': [round(w['offset_m'], 6) for w in wall_modes],
        'spacing_m': spacing_m,
        'start_s_m': start_s,
        'start_views': model['data_derived']['start_view_count'],
        'common_support_m': support_high - support_low,
        'pilot_distance_after_start_m': pilot_length_m,
        'lane_count': route_data['row_count'],
        'waypoints': len(route_points),
        'route_length_m': route_length_m,
        'wall_clearances_m': wall_clearances,
        'minimum_wall_clearance_m': min(wall_clearances),
        'allowed_polygon_contains_working_route': allowed.covers(working_route_line),
        'output': str(OUT / 'route_with_entry_candidate.json'),
    }, indent=2))


if __name__ == '__main__':
    main()
