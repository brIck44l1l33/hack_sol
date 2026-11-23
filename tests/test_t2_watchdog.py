#!/usr/bin/env python3
"""T2: verify hold (watchdog) transition time after input stream stops.

Subscribes /lowcmd, publishes a burst to /lowcmd_bare with a distinctive
dq=2.0 signature (well inside [-20, 20]).  After the burst stops, measures
the sim-time gap between the last /lowcmd with dq=2.0 and the first /lowcmd
with dq=0, tau=0 (hold).  Requires --ros-args -p use_sim_time:=true.
"""
import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from unitree_go.msg import LowCmd


class WatchdogTest(Node):
    def __init__(self, rate_hz: float, n: int, expected_timeout: float):
        super().__init__('t2_watchdog_test')
        self.rate_hz = rate_hz
        self.n = n
        self.expected_timeout = expected_timeout
        self.cmds = []
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            depth=50,
        )
        self.pub = self.create_publisher(LowCmd, '/lowcmd_bare', qos)
        self.sub = self.create_subscription(LowCmd, '/lowcmd', self.on_lowcmd, qos)

    def now_sim(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_lowcmd(self, msg):
        m0 = msg.motor_cmd[0]
        self.cmds.append({
            't': self.now_sim(),
            'q0': m0.q,
            'dq': m0.dq,
            'kp': m0.kp,
            'kd': m0.kd,
            'tau': m0.tau,
            'mode': m0.mode,
        })

    def make_cmd(self, dq_value):
        cmd = LowCmd()
        for i in range(12):
            cmd.motor_cmd[i].mode = 10
            cmd.motor_cmd[i].q = 0.0
            cmd.motor_cmd[i].dq = float(dq_value)
            cmd.motor_cmd[i].kp = 50.0
            cmd.motor_cmd[i].kd = 1.0
            cmd.motor_cmd[i].tau = 0.0
        return cmd

    def run(self) -> int:
        time.sleep(2.0)
        for _ in range(50):
            rclpy.spin_once(self, timeout_sec=0.01)
        if not self.cmds:
            self.get_logger().error('No /lowcmd yet')
            return 1
        if self.cmds[-1]['t'] == 0.0:
            self.get_logger().error('No /clock received; pass --ros-args -p use_sim_time:=true')
            return 1

        self.get_logger().info(
            f'Sending {self.n} commands at {self.rate_hz} Hz with dq=2.0'
        )
        period = 1.0 / self.rate_hz
        t0 = time.time()
        for k in range(self.n):
            self.pub.publish(self.make_cmd(2.0))
            rclpy.spin_once(self, timeout_sec=0.0)
            sleep = t0 + (k + 1) * period - time.time()
            if sleep > 0:
                time.sleep(sleep)

        wait = self.expected_timeout + 0.5
        self.get_logger().info(f'Silent for {wait:.2f}s; waiting for hold...')
        t_end = time.time() + wait
        while time.time() < t_end:
            rclpy.spin_once(self, timeout_sec=0.01)

        return self.analyze()

    def analyze(self) -> int:
        last_stream = None
        for i, c in enumerate(self.cmds):
            if abs(c['dq'] - 2.0) < 0.05:
                last_stream = i
        if last_stream is None:
            self.get_logger().error('No /lowcmd with dq=2.0 observed')
            return 1
        t_last = self.cmds[last_stream]['t']

        first_hold = None
        for i in range(last_stream + 1, len(self.cmds)):
            c = self.cmds[i]
            if abs(c['dq']) < 0.01 and abs(c['tau']) < 0.01 and c['mode'] == 10:
                first_hold = i
                break
        if first_hold is None:
            self.get_logger().error('No hold (dq=0, tau=0) observed after stream')
            return 1
        t_hold = self.cmds[first_hold]['t']
        delta = t_hold - t_last

        self.get_logger().info(
            f'last streaming at t={t_last:.4f}s, first hold at t={t_hold:.4f}s, '
            f'delta={delta*1000:.1f} ms sim '
            f'(expected <= {self.expected_timeout*1000:.0f} ms)'
        )

        tol = 0.05
        if delta > self.expected_timeout + tol:
            self.get_logger().error(
                f'FAIL: {delta*1000:.1f} ms > {(self.expected_timeout+tol)*1000:.0f} ms'
            )
            return 1

        self.get_logger().info('PASS: watchdog transition within budget')
        return 0


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--rate-hz', type=float, default=20.0)
    parser.add_argument('--n', type=int, default=10)
    parser.add_argument('--expected-timeout', type=float, default=0.2,
                        help='input_timeout_s from safety_params.yaml')
    args, _ = parser.parse_known_args()

    rclpy.init()
    node = WatchdogTest(args.rate_hz, args.n, args.expected_timeout)
    try:
        rc = node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(rc)


if __name__ == '__main__':
    main()
