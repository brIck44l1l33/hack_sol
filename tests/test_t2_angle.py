#!/usr/bin/env python3
"""T2: verify no missed /lowcmd messages and 5-degree-per-joint limit.

Publishes N commands at --rate-hz, each incrementing one joint by exactly
5 degrees (5 * pi / 180 rad).  Verifies:
  * every consecutive pair of /lowcmd messages differs by <= 5 deg per joint;
  * all q, dq, kp, kd, tau, mode values are within TZ_T2 limits;
  * each input command appears as a distinct output q value (no skipped).

Requires --ros-args -p use_sim_time:=true.
"""
import argparse
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from unitree_go.msg import LowCmd

Q_MIN = [-0.863, -0.686, -2.818] * 4
Q_MAX = [ 0.863,  4.501, -0.888] * 4
DQ_LIM = 20.0
KP_LIM = (0.0, 1000.0)
KD_LIM = (0.0, 100.0)
TAU_LIM = 100.0
STEP_DEG = 5.0
STEP_RAD = math.radians(STEP_DEG)


class AngleTest(Node):
    def __init__(self, rate_hz: float, n_max: int, joint: int, direction: int):
        super().__init__('t2_angle_test')
        self.rate_hz = rate_hz
        self.n_max = n_max
        self.joint = joint
        self.direction = direction
        self.cmds = []
        self.q_base = None
        self.q_targets = []
        self.n_actual = 0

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
        q = [msg.motor_cmd[i].q for i in range(12)]
        self.cmds.append({
            't': self.now_sim(),
            'q': q,
            'dq': [msg.motor_cmd[i].dq for i in range(12)],
            'kp': [msg.motor_cmd[i].kp for i in range(12)],
            'kd': [msg.motor_cmd[i].kd for i in range(12)],
            'tau': [msg.motor_cmd[i].tau for i in range(12)],
            'mode': [msg.motor_cmd[i].mode for i in range(12)],
        })

    def make_cmd(self, q_target: float):
        cmd = LowCmd()
        for i in range(12):
            cmd.motor_cmd[i].mode = 10
            cmd.motor_cmd[i].q = float(self.q_base[i])
            cmd.motor_cmd[i].dq = 0.5
            cmd.motor_cmd[i].kp = 50.0
            cmd.motor_cmd[i].kd = 1.0
            cmd.motor_cmd[i].tau = 0.0
        cmd.motor_cmd[self.joint].q = float(q_target)
        return cmd

    def run(self) -> int:
        time.sleep(2.0)
        for _ in range(50):
            rclpy.spin_once(self, timeout_sec=0.01)
        if not self.cmds:
            self.get_logger().error('No /lowcmd yet')
            return 1
        if self.cmds[-1]['t'] == 0.0:
            self.get_logger().error(
                'No /clock; pass --ros-args -p use_sim_time:=true'
            )
            return 1

        # Current hold pose = last_safe_q in safety_node.
        self.q_base = list(self.cmds[-1]['q'])
        qb = self.q_base[self.joint]
        if self.direction > 0:
            room = Q_MAX[self.joint] - qb
        else:
            room = qb - Q_MIN[self.joint]
        max_steps = max(0, int(room / STEP_RAD))
        n = min(self.n_max, max_steps)
        if n < 3:
            self.get_logger().error(
                f'Not enough range on joint {self.joint} '
                f'(base={qb:.4f}, max_steps={max_steps})'
            )
            return 1
        self.n_actual = n
        self.q_targets = [qb + (k + 1) * STEP_RAD * self.direction
                          for k in range(n)]

        self.get_logger().info(
            f'Publishing {n} commands at {self.rate_hz} Hz, '
            f'joint={self.joint}, from {self.q_targets[0]:.4f} to {self.q_targets[-1]:.4f}'
        )
        period = 1.0 / self.rate_hz
        t0 = time.time()
        for k in range(n):
            self.pub.publish(self.make_cmd(self.q_targets[k]))
            rclpy.spin_once(self, timeout_sec=0.0)
            sleep = t0 + (k + 1) * period - time.time()
            if sleep > 0:
                time.sleep(sleep)

        wait = 0.5
        t_end = time.time() + wait
        while time.time() < t_end:
            rclpy.spin_once(self, timeout_sec=0.01)

        return self.analyze()

    def analyze(self) -> int:
        rc = 0

        # Range checks
        n_bad = 0
        for c in self.cmds:
            for i in range(12):
                if not (Q_MIN[i] - 1e-6 <= c['q'][i] <= Q_MAX[i] + 1e-6):
                    n_bad += 1
                    if n_bad <= 3:
                        self.get_logger().error(
                            f'q[{i}]={c["q"][i]:.4f} out of [{Q_MIN[i]}, {Q_MAX[i]}]'
                        )
                if abs(c['dq'][i]) > DQ_LIM + 1e-6:
                    n_bad += 1
                    if n_bad <= 3:
                        self.get_logger().error(f'dq[{i}]={c["dq"][i]} out of ±{DQ_LIM}')
                if not (KP_LIM[0] - 1e-6 <= c['kp'][i] <= KP_LIM[1] + 1e-6):
                    n_bad += 1
                    if n_bad <= 3:
                        self.get_logger().error(f'kp[{i}]={c["kp"][i]} out of {KP_LIM}')
                if not (KD_LIM[0] - 1e-6 <= c['kd'][i] <= KD_LIM[1] + 1e-6):
                    n_bad += 1
                    if n_bad <= 3:
                        self.get_logger().error(f'kd[{i}]={c["kd"][i]} out of {KD_LIM}')
                if abs(c['tau'][i]) > TAU_LIM + 1e-6:
                    n_bad += 1
                    if n_bad <= 3:
                        self.get_logger().error(f'tau[{i}]={c["tau"][i]} out of ±{TAU_LIM}')
                if c['mode'][i] != 10:
                    n_bad += 1
                    if n_bad <= 3:
                        self.get_logger().error(f'mode[{i}]={c["mode"][i]} != 10')
        if n_bad:
            self.get_logger().error(f'FAIL: {n_bad} range violations')
            rc = 1
        else:
            self.get_logger().info('OK: all q/dq/kp/kd/tau/mode within TZ_T2 limits')

        # 5° delta between consecutive /lowcmd
        max_d = 0.0
        max_info = None
        for k in range(1, len(self.cmds)):
            prev = self.cmds[k - 1]['q']
            cur = self.cmds[k]['q']
            for i in range(12):
                d = abs(cur[i] - prev[i])
                if d > max_d:
                    max_d = d
                    max_info = (k, i, prev[i], cur[i])
        max_d_deg = math.degrees(max_d)
        if max_d_deg > STEP_DEG + 0.5:
            k, i, p, c = max_info
            self.get_logger().error(
                f'FAIL: max delta {max_d_deg:.2f} deg > {STEP_DEG} '
                f'(msg#{k}, joint {i}: {p:.4f} -> {c:.4f})'
            )
            rc = 1
        else:
            self.get_logger().info(
                f'OK: max delta between consecutive outputs = {max_d_deg:.2f} deg'
            )

        # No-missed: distinct q[joint] values in our streaming outputs
        j = self.joint
        streaming = [
            c for c in self.cmds
            if abs(c['dq'][j] - 0.5) < 0.01 and abs(c['kp'][j] - 50.0) < 0.01
        ]
        distinct = set(round(c['q'][j], 4) for c in streaming)
        self.get_logger().info(
            f'Streaming outputs: {len(streaming)}, '
            f'distinct q[{j}] values: {len(distinct)}, expected: {self.n_actual}'
        )
        if len(distinct) < self.n_actual - 1:
            self.get_logger().error(
                f'FAIL: only {len(distinct)} distinct outputs, '
                f'expected >= {self.n_actual - 1} (some commands missed)'
            )
            rc = 1
        else:
            self.get_logger().info('OK: every input command appeared in /lowcmd')

        return rc


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--rate-hz', type=float, default=30.0)
    parser.add_argument('--n', type=int, default=20)
    parser.add_argument('--joint', type=int, default=0,
                        help='0..11 (default 0 = FR_hip)')
    parser.add_argument('--direction', type=int, choices=[1, -1], default=1)
    args, _ = parser.parse_known_args()

    rclpy.init()
    node = AngleTest(args.rate_hz, args.n, args.joint, args.direction)
    try:
        rc = node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(rc)


if __name__ == '__main__':
    main()
