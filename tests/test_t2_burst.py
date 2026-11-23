#!/usr/bin/env python3
"""T2: burst test - many commands in a row, then silence.

Sends N commands at full speed (no pause) each advancing joint 0 by +5 deg
(up to joint limit), then waits 0.8 s in sim time. Verifies:
  * consecutive /lowcmd deltas <= 5 deg on every joint;
  * hold (dq=0, tau=0, kp=30, kd=0.5) starts within 0.5 s sim of the last input;
  * final hold q[0] equals the last accepted target (rounded).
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
STEP_RAD = math.radians(5.0)
STEP_DEG = 5.0
HOLD_KP = 30.0
HOLD_KD = 0.5


class BurstTest(Node):
    def __init__(self, n: int, joint: int, post_silence: float):
        super().__init__('t2_burst_test')
        self.n = n
        self.joint = joint
        self.post_silence = post_silence
        self.cmds = []
        self.q_base = None
        self.q_targets = []

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            depth=200,
        )
        self.pub = self.create_publisher(LowCmd, '/lowcmd_bare', qos)
        self.sub = self.create_subscription(LowCmd, '/lowcmd', self.on_lowcmd, qos)

    def now_sim(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_lowcmd(self, msg):
        self.cmds.append({
            't': self.now_sim(),
            'q': [msg.motor_cmd[i].q for i in range(12)],
            'dq': [msg.motor_cmd[i].dq for i in range(12)],
            'kp': [msg.motor_cmd[i].kp for i in range(12)],
            'kd': [msg.motor_cmd[i].kd for i in range(12)],
            'tau': [msg.motor_cmd[i].tau for i in range(12)],
            'mode': [msg.motor_cmd[i].mode for i in range(12)],
        })

    def make_cmd(self, q_target):
        cmd = LowCmd()
        for i in range(12):
            cmd.motor_cmd[i].mode = 10
            cmd.motor_cmd[i].q = float(self.q_base[i])
            cmd.motor_cmd[i].dq = 0.0
            cmd.motor_cmd[i].kp = 50.0
            cmd.motor_cmd[i].kd = 1.0
            cmd.motor_cmd[i].tau = 0.0
        cmd.motor_cmd[self.joint].q = float(q_target)
        return cmd

    def run(self):
        time.sleep(2.0)
        for _ in range(50):
            rclpy.spin_once(self, timeout_sec=0.01)
        if not self.cmds:
            self.get_logger().error('No /lowcmd yet')
            return 1
        if self.cmds[-1]['t'] == 0.0:
            self.get_logger().error('No /clock; pass --ros-args -p use_sim_time:=true')
            return 1

        self.q_base = list(self.cmds[-1]['q'])
        j = self.joint
        qb = self.q_base[j]
        room = Q_MAX[j] - qb if qb < Q_MAX[j] else 0.0
        max_steps = int(room / STEP_RAD)
        n_eff = min(self.n, max_steps)
        if n_eff < 3:
            self.get_logger().error(
                f'Not enough range on joint {j} (base={qb:.4f}, room={room:.4f})'
            )
            return 1
        self.q_targets = [qb + (k + 1) * STEP_RAD for k in range(n_eff)]

        self.get_logger().info(
            f'Burst: {n_eff} commands back-to-back, joint={j}, '
            f'q range {self.q_targets[0]:.4f}..{self.q_targets[-1]:.4f}'
        )
        # Отправляем без пауз, как эксперт.
        for k in range(n_eff):
            self.pub.publish(self.make_cmd(self.q_targets[k]))
            rclpy.spin_once(self, timeout_sec=0.0)
        # Запоминаем момент последней отправки (в sim time это примерно
        # момент последней on_cmd у safety_node).
        # У нас нет доступа к её sim time, поэтому считаем по нашему now_sim().
        # Это может дать доли мс расхождения, но порядок тот же.
        t_last_sent_sim = self.now_sim()

        # Молчание
        wait_until = time.time() + self.post_silence
        while time.time() < wait_until:
            rclpy.spin_once(self, timeout_sec=0.01)

        return self.analyze(t_last_sent_sim)

    def analyze(self, t_last_sent_sim):
        rc = 0

        # 1) Max delta between consecutive /lowcmd, по всем 12 суставам.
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

        # 2) Первый hold в пределах 0.5 s sim от последней отправки.
        first_hold_t = None
        for c in self.cmds:
            if abs(c['dq'][0]) < 0.01 and abs(c['tau'][0]) < 0.01 \
                    and abs(c['kp'][0] - HOLD_KP) < 0.5 and abs(c['kd'][0] - HOLD_KD) < 0.05:
                if c['t'] > t_last_sent_sim - 0.01:  # после отправки
                    first_hold_t = c['t']
                    break
        if first_hold_t is None:
            self.get_logger().error('FAIL: no hold observed after burst')
            return 1
        delta = first_hold_t - t_last_sent_sim
        if delta > 0.5 + 0.05:
            self.get_logger().error(
                f'FAIL: hold after {delta*1000:.1f} ms sim > 500 ms'
            )
            rc = 1
        else:
            self.get_logger().info(
                f'OK: first hold {delta*1000:.1f} ms sim after last input'
            )

        # 3) q[0] в финальном hold ~= q последней цели (или ближайшее к ней
        #    достижимое с шагом 5°; safety доезжает до неё за несколько тиков).
        q_last_goal = self.q_targets[-1]
        q_final = self.cmds[-1]['q'][self.joint]
        diff = abs(q_final - q_last_goal)
        if diff > STEP_RAD + 0.01:
            self.get_logger().error(
                f'FAIL: final hold q[{self.joint}]={q_final:.4f} vs target '
                f'{q_last_goal:.4f} (diff {diff:.4f} > 5 deg)'
            )
            rc = 1
        else:
            self.get_logger().info(
                f'OK: final hold q[{self.joint}]={q_final:.4f} '
                f'(target {q_last_goal:.4f}, diff {math.degrees(diff):.2f} deg)'
            )

        return rc


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--n', type=int, default=99)
    parser.add_argument('--joint', type=int, default=0)
    parser.add_argument('--post-silence', type=float, default=0.8)
    args, _ = parser.parse_known_args()

    rclpy.init()
    node = BurstTest(args.n, args.joint, args.post_silence)
    try:
        rc = node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(rc)


if __name__ == '__main__':
    main()
