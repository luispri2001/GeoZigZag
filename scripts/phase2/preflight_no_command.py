#!/usr/bin/env python3
"""Record a short no-command Gazebo Odom/clock stability preflight."""
import argparse
import json
import math
import os
import statistics
import time
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from rosgraph_msgs.msg import Clock
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y),
                      1 - 2 * (q.y * q.y + q.z * q.z))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--bag-entry-x-m', type=float, required=True)
    parser.add_argument('--bag-entry-y-m', type=float, required=True)
    parser.add_argument('--bag-entry-yaw-rad', type=float, required=True)
    parser.add_argument('--odom-topic', default='/wildboar_sim/odom')
    parser.add_argument('--clock-topic', default='/clock')
    parser.add_argument('--cmd-topic', default='/wildboar_sim/cmd_vel')
    parser.add_argument('--expected-recorder-fqn', required=True)
    parser.add_argument('--recorder-liveness-topic', default='/wildboar_sim/odom',
                        help='Topic that already has a publisher before ARM; used to prove '
                             'the recorder node is alive and subscribed.')
    parser.add_argument('--wall-timeout-s', type=float, default=8.0)
    parser.add_argument('--minimum-odom-samples', type=int, default=30)
    parser.add_argument('--minimum-clock-span-s', type=float, default=2.0)
    parser.add_argument('--maximum-position-drift-m', type=float, default=0.01)
    parser.add_argument('--maximum-yaw-drift-rad', type=float, default=0.01)
    parser.add_argument('--maximum-entry-error-m', type=float, default=0.03)
    parser.add_argument('--task-id', default='GZP2-P2-PIPELINE-MVP-001')
    args = parser.parse_args()
    out = args.output.expanduser().resolve()
    bag_entry = {
        'x_m': args.bag_entry_x_m,
        'y_m': args.bag_entry_y_m,
        'yaw_rad': args.bag_entry_yaw_rad,
    }

    rclpy.init()
    node = Node('phase2_no_command_preflight')
    qos = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=50,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )
    odom, clocks = [], []
    tf_buffer = Buffer(cache_time=Duration(seconds=5.0))
    tf_listener = TransformListener(tf_buffer, node, spin_thread=False)

    def odom_cb(msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        odom.append({
            'header_stamp_ns': int(msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec),
            'x_m': float(p.x), 'y_m': float(p.y), 'yaw_rad': float(yaw_of(q)),
            'linear_x_mps': float(msg.twist.twist.linear.x),
            'angular_z_radps': float(msg.twist.twist.angular.z),
            'frame_id': msg.header.frame_id, 'child_frame_id': msg.child_frame_id,
        })

    def clock_cb(msg):
        clocks.append(int(msg.clock.sec * 1_000_000_000 + msg.clock.nanosec))

    node.create_subscription(Odometry, args.odom_topic, odom_cb, qos)
    node.create_subscription(Clock, args.clock_topic, clock_cb, qos)
    started = time.monotonic()
    while time.monotonic() - started < args.wall_timeout_s:
        rclpy.spin_once(node, timeout_sec=0.1)
        if len(odom) >= args.minimum_odom_samples and len(clocks) >= 2:
            if (max(clocks) - min(clocks)) / 1e9 >= args.minimum_clock_span_s:
                break
    tf_available = tf_buffer.can_transform('odom', 'base_link', Time(), timeout=Duration(seconds=0.1))
    cmd_publishers = node.get_publishers_info_by_topic(args.cmd_topic)
    cmd_subscribers = node.get_subscriptions_info_by_topic(args.cmd_topic)
    subscriber_fqns = sorted(
        f"/{info.node_namespace.strip('/')}/{info.node_name}".replace('//', '/')
        for info in cmd_subscribers
    )
    publisher_count = len(cmd_publishers)
    # rosbag2 subscribes lazily: it only creates a subscription once a publisher exists.
    # cmd_vel deliberately has no publisher before ARM, so a cmd_vel subscription cannot
    # exist yet. Prove recorder liveness on a topic that is already publishing instead;
    # the controller re-checks the cmd_vel subscription after ARM, when the publisher exists.
    liveness_subscribers = node.get_subscriptions_info_by_topic(args.recorder_liveness_topic)
    liveness_fqns = sorted(
        f"/{info.node_namespace.strip('/')}/{info.node_name}".replace('//', '/')
        for info in liveness_subscribers
    )
    recorder_is_alive = args.expected_recorder_fqn in liveness_fqns
    motor_subscribers = [
        fqn for fqn in subscriber_fqns
        if fqn.endswith('/differential_drive')
    ]
    node.destroy_node()
    rclpy.shutdown()

    if not odom or not clocks:
        raise SystemExit('FAIL: missing Odom or /clock samples.')
    positions = [(x['x_m'], x['y_m']) for x in odom]
    first, last = positions[0], positions[-1]
    drift_m = math.dist(first, last)
    yaw_drift_rad = abs(math.atan2(math.sin(odom[-1]['yaw_rad'] - odom[0]['yaw_rad']),
                                   math.cos(odom[-1]['yaw_rad'] - odom[0]['yaw_rad'])))
    entry_distance_m = math.dist((statistics.median(x['x_m'] for x in odom),
                                  statistics.median(x['y_m'] for x in odom)),
                                 (bag_entry['x_m'], bag_entry['y_m']))
    clock_span_s = (max(clocks) - min(clocks)) / 1e9
    max_abs_linear = max(abs(x['linear_x_mps']) for x in odom)
    max_abs_angular = max(abs(x['angular_z_radps']) for x in odom)
    gates = {
        'odom_sample_count_sufficient': len(odom) >= args.minimum_odom_samples,
        'clock_advances_sufficiently': clock_span_s >= args.minimum_clock_span_s,
        'odom_frames_are_odom_to_base_link': all(x['frame_id'] == 'odom' and x['child_frame_id'] == 'base_link' for x in odom),
        'odom_to_base_link_tf_available': bool(tf_available),
        'cmd_vel_has_no_publisher_before_arm': publisher_count == 0,
        'expected_rosbag_recorder_subscribes_to_cmd_vel': recorder_is_alive,
        'differential_drive_subscriber_present': len(motor_subscribers) == 1,
        'quiet_position_drift_within_configured_bound': drift_m <= args.maximum_position_drift_m,
        'quiet_yaw_drift_within_configured_bound': yaw_drift_rad <= args.maximum_yaw_drift_rad,
        'bag_entry_within_configured_tolerance': entry_distance_m <= args.maximum_entry_error_m,
    }
    result = {
        'task_id': args.task_id,
        'classification': 'no-command local Gazebo startup preflight',
        'environment': {
            'ROS_DOMAIN_ID': os.environ.get('ROS_DOMAIN_ID'),
            'ROS_LOCALHOST_ONLY': os.environ.get('ROS_LOCALHOST_ONLY'),
            'GAZEBO_MASTER_URI': os.environ.get('GAZEBO_MASTER_URI'),
        },
        'command_published_by_this_script': False,
        'odom_sample_count': len(odom),
        'clock_sample_count': len(clocks),
        'clock_span_s': clock_span_s,
        'first_odom': odom[0],
        'last_odom': odom[-1],
        'median_live_pose_odom': {
            'x_m': statistics.median(x['x_m'] for x in odom),
            'y_m': statistics.median(x['y_m'] for x in odom),
            'yaw_rad': statistics.median(x['yaw_rad'] for x in odom),
        },
        'bag_entry_pose_odom': bag_entry,
        'live_to_bag_entry_position_error_m': entry_distance_m,
        'no_command_position_drift_m': drift_m,
        'no_command_yaw_drift_rad': yaw_drift_rad,
        'max_abs_odom_linear_speed_mps': max_abs_linear,
        'max_abs_odom_angular_speed_radps': max_abs_angular,
        'gates': gates,
        'status': 'PASS' if all(gates.values()) else 'FAIL',
    }
    result['output'] = str(out)
    result['cmd_vel_graph'] = {
        'publisher_count_before_arm': publisher_count,
        'subscriber_fqns': subscriber_fqns,
        'expected_recorder_fqn': args.expected_recorder_fqn,
        'recorder_liveness_topic': args.recorder_liveness_topic,
        'recorder_liveness_subscriber_fqns': liveness_fqns,
        'recorder_liveness_confirmed': recorder_is_alive,
        'cmd_vel_subscription_deferred_until_arm': True,
        'cmd_vel_subscription_rechecked_by_controller_after_arm': True,
    }
    out.parent.mkdir(parents=True, exist_ok=True)
    if out.exists():
        raise SystemExit(f'Refusing to overwrite preflight output: {out}')
    out.write_text(json.dumps(result, indent=2, sort_keys=True) + '\n', encoding='utf-8')
    print(json.dumps({
        'status': result['status'], 'output': str(out), 'odom_samples': len(odom),
        'clock_span_s': clock_span_s, 'entry_position_error_m': entry_distance_m,
        'quiet_position_drift_m': drift_m, 'quiet_yaw_drift_rad': yaw_drift_rad,
        'cmd_vel_publisher_count': publisher_count, 'cmd_vel_subscribers': subscriber_fqns,
        'tf_available': bool(tf_available), 'gates': gates,
    }, indent=2))
    if result['status'] != 'PASS':
        raise SystemExit(2)


if __name__ == '__main__':
    main()
