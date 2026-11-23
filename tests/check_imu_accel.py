#!/usr/bin/env python3
"""Read-only acceleration check, inside a ROS-sourced participant as user ros."""
import argparse
import json
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import AccelWithCovarianceStamped
from sensor_msgs.msg import Imu


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def summarize(samples):
    if not samples:
        return {'samples': 0}
    values = [v for _, v in samples]
    mean = [sum(v[i] for v in values) / len(values) for i in range(3)]
    std = [math.sqrt(sum((v[i] - mean[i]) ** 2 for v in values) / len(values)) for i in range(3)]
    duration = samples[-1][0] - samples[0][0]
    return {'samples': len(values), 'duration_sim_s': duration,
            'rate_sim_hz': (len(values) - 1) / duration if duration > 0 else None,
            'mean_mps2': mean, 'std_mps2': std,
            'mean_vector_norm_mps2': math.sqrt(sum(v * v for v in mean)),
            'mean_sample_norm_mps2': sum(math.sqrt(sum(x*x for x in v)) for v in values) / len(values)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=float, default=10., help='simulation seconds')
    parser.add_argument('--wall-timeout', type=float, default=180.)
    parser.add_argument('--stationary', action='store_true', help='YOU confirm that the trunk remains still')
    parser.add_argument('--mean-limit', type=float, default=.2, help='local diagnostic limit, m/s^2; not a T4 requirement')
    args = parser.parse_args()
    if not all(math.isfinite(v) and v > 0 for v in (args.seconds, args.wall_timeout, args.mean_limit)):
        parser.error('durations and mean-limit must be positive finite numbers')
    rclpy.init()
    node = Node('t4_acceleration_check')
    buffers = {key: [] for key in ('raw_imu', 'trunk_corrected', 'odom_filtered')}
    invalid = [0]

    def receive(key, msg):
        vector = msg.linear_acceleration if key == 'raw_imu' else msg.accel.accel.linear
        t, v = stamp(msg), (vector.x, vector.y, vector.z)
        expected = {'trunk_corrected': 'trunk', 'odom_filtered': 'odom'}.get(key)
        if not all(math.isfinite(x) for x in (t, *v)) or (expected and msg.header.frame_id != expected):
            invalid[0] += 1
            return
        buf = buffers[key]
        if buf and t <= buf[-1][0]:
            invalid[0] += 1
            return
        buf.append((t, v))

    subscriptions = [node.create_subscription(Imu, '/imu/data', lambda m: receive('raw_imu', m), qos_profile_sensor_data)]
    for key, topic in (('trunk_corrected', '/t4/imu_accel'), ('odom_filtered', '/t4/imu_accel_filtered')):
        subscriptions.append(node.create_subscription(AccelWithCovarianceStamped, topic,
                             lambda m, key=key: receive(key, m), qos_profile_sensor_data))
    deadline = time.monotonic() + args.wall_timeout
    complete = False
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            complete = all(len(buffers[key]) > 1 and buffers[key][-1][0] - buffers[key][0][0] >= args.seconds
                           for key in ('trunk_corrected', 'odom_filtered'))
            if complete:
                break
    finally:
        node.destroy_node()
        rclpy.shutdown()
    result = {'scope': 'read-only IMU diagnostic; no movement commands, no odometry scoring',
              'complete': complete, 'invalid_messages': invalid[0],
              'channels': {key: summarize(value) for key, value in buffers.items()}}
    if args.stationary and complete:
        result['stationary_mean_limit_mps2'] = args.mean_limit
        result['stationary_mean_pass'] = all(result['channels'][key]['mean_vector_norm_mps2'] <= args.mean_limit
                                            for key in ('trunk_corrected', 'odom_filtered'))
    print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))
    if not complete or invalid[0]:
        return 1
    return 2 if result.get('stationary_mean_pass') is False else 0


if __name__ == '__main__':
    raise SystemExit(main())
