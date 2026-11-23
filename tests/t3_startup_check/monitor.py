#!/usr/bin/env python3
"""ROS observer / test velocity source. Report timings in simulation time.

Imports ROS only in main, so report logic can be checked without ROS installed.
"""
import argparse
from collections import deque
import json
import math
from pathlib import Path
import re
import time

QMIN = [-0.863, -0.686, -2.818]*4
QMAX = [0.863, 4.501, -0.888]*4


def write_json(path, data):
    temp = path.with_suffix(path.suffix + '.tmp')
    temp.write_text(json.dumps(data, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
    temp.replace(path)


def signature(motors):
    return tuple((int(m.mode), float(m.q), float(m.dq), float(m.kp), float(m.kd), float(m.tau))
                 for m in motors[:12])


def matches(left, right):
    return len(left) == len(right) == 12 and all(
        a[0] == b[0] and all(abs(x-y) <= 2e-6 for x, y in zip(a[1:], b[1:]))
        for a, b in zip(left, right))


class Audit:
    def __init__(self, speed, duration, deadline):
        self.speed, self.duration, self.deadline = speed, duration, deadline
        self.clock = None
        self.origin = None
        self.events = {}
        self.counts = {name: 0 for name in ('cmd_vel', 'lowstate', 'lowcmd_bare', 'lowcmd')}
        self.times = {name: [] for name in self.counts}
        self.bare = deque(maxlen=100)
        self.recent_safe = deque(maxlen=100)
        self.baseline_q = None
        self.max_q_change = 0.0
        self.max_torque = 0.0
        self.invalid_safe = 0
        self.clock_reset = False
        self.uninstrumented_policy_log = False
        self.graph = {}

    def arm(self):
        if self.clock is None:
            raise ValueError('Cannot arm without /clock')
        self.origin = self.clock

    def event(self, name, when=None):
        if name not in self.events and self.origin is not None:
            value = self.clock if when is None else when
            if value is not None and value >= self.origin - 1e-6:
                self.events[name] = value

    def sample(self, name):
        if self.origin is None or self.clock is None:
            return False
        self.counts[name] += 1
        self.times[name].append(self.clock)
        self.event('first_' + name)
        return True

    def log(self, name, message):
        if name != 'go1_rl_controller' or self.origin is None:
            return
        parsed = re.search(r'sim_time_s=([0-9.eE+-]+)', message)
        stamp = float(parsed.group(1)) if parsed else None
        if 'Controller phase: policy' in message:
            if stamp is None:
                self.uninstrumented_policy_log = True
            else:
                self.event('policy_enabled', stamp)
        elif 'Controller phase: standing' in message and stamp is not None:
            self.event('standing_started', stamp)
        elif 'T3 state received:' in message and stamp is not None:
            self.event('controller_received_state', stamp)
        elif 'T3 command received:' in message and stamp is not None:
            vx = re.search(r'vx=([0-9.eE+-]+)', message)
            if vx and abs(float(vx.group(1)) - self.speed) < 1e-5:
                self.event('controller_received_command', stamp)

    def cmd(self, message):
        if self.sample('cmd_vel') and abs(float(message.linear.x)-self.speed) < 1e-5:
            self.event('test_command_observed')

    def bare_command(self, message):
        if self.sample('lowcmd_bare'):
            self.bare.append((self.clock, signature(message.motor_cmd)))
            self.find_match()

    def safe_command(self, message):
        if not self.sample('lowcmd'):
            return
        sig = signature(message.motor_cmd)
        valid = len(sig) == 12 and all(
            m[0] == 10 and all(math.isfinite(x) for x in m[1:])
            and QMIN[i]-1e-6 <= m[1] <= QMAX[i]+1e-6 for i, m in enumerate(sig))
        if not valid:
            self.invalid_safe += 1
        self.recent_safe.append((self.clock, sig))
        self.find_match()

    def find_match(self):
        if 'matched_safe_output' in self.events:
            return
        # DDS callbacks for different topics may arrive out of causal order.
        # Compare retained messages without treating callback order as proof.
        for safe_time, safe in reversed(self.recent_safe):
            for bare_time, bare in reversed(self.bare):
                if abs(safe_time-bare_time) <= 0.1 and matches(safe, bare):
                    self.event('matched_bare_request', bare_time)
                    self.event('matched_safe_output', safe_time)
                    return

    def state(self, message):
        if not self.sample('lowstate'):
            return
        motors = message.motor_state[:12]
        q = [float(m.q) for m in motors]
        if len(q) != 12 or not all(math.isfinite(x) for x in q):
            return
        if self.baseline_q is None:
            self.baseline_q = q
        change = max(abs(x-y) for x, y in zip(q, self.baseline_q))
        torques = [abs(float(m.tau_est)) for m in motors if math.isfinite(float(m.tau_est))]
        torque = max(torques, default=0.0)
        self.max_q_change = max(self.max_q_change, change)
        self.max_torque = max(self.max_torque, torque)
        if ('matched_safe_output' in self.events and
                self.clock >= self.events['matched_safe_output'] and
                change > 0.005 and torque > 0.001 and any(m.mode == 10 for m in motors)):
            self.event('actuator_response_observed')

    def report(self):
        relative = {name: round(value-self.origin, 6) for name, value in self.events.items()}
        policy = relative.get('policy_enabled')
        rates = {}
        for name, values in self.times.items():
            rates[name] = (round((len(values)-1)/(values[-1]-values[0]), 2)
                           if len(values) > 1 and values[-1] > values[0] else None)
        graph_ok = all(len(self.graph.get(topic, {}).get('publishers', [])) == 1
                       for topic in ('/lowcmd_bare', '/lowcmd'))
        deadline_status = ('NOT_OBSERVED' if policy is None else
                           'PASS_LOCAL' if policy <= self.deadline else 'LATE_LOCAL')
        return {
            'origin': 'Explicit local marker BEFORE docker start of fresh Participant; not the private Judge origin',
            'origin_sim_time_s': self.origin,
            'deadline_s': self.deadline,
            'policy_startup_status': deadline_status,
            'policy_startup_s': policy,
            'uninstrumented_policy_log_seen': self.uninstrumented_policy_log,
            'events_since_origin_s': relative,
            'observed_message_counts': self.counts,
            'estimated_rates_hz': rates,
            'single_bare_and_safe_publisher': graph_ok,
            'safe_messages_with_invalid_fields_or_bounds': self.invalid_safe,
            'max_observed_joint_change_rad': self.max_q_change,
            'max_observed_tau_est_nm': self.max_torque,
            'clock_reset_during_test': self.clock_reset,
            'graph': self.graph,
            'limits': [
                'Topic callback times use the most recent /clock and have clock/discovery latency.',
                'Controller log times use its internal ROS clock.',
                'Matching messages and actuator telemetry are integration evidence, not per-message causal proof.',
                'This test publisher emulates cmd_vel only; no private Judge or scoring is run.',
            ],
        }


def main():
    from geometry_msgs.msg import Twist
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from rosgraph_msgs.msg import Clock
    from rcl_interfaces.msg import Log
    from unitree_go.msg import LowCmd, LowState

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=Path('/results'))
    parser.add_argument('--speed', type=float, default=0.3)
    parser.add_argument('--duration', type=float, default=8.0)
    parser.add_argument('--deadline', type=float, default=1.5)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    audit = Audit(args.speed, args.duration, args.deadline)
    rclpy.init(args=[])
    node = Node('t3_startup_audit')
    best = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT,
                      durability=DurabilityPolicy.VOLATILE)
    reliable = QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.VOLATILE)
    publisher = node.create_publisher(Twist, '/cmd_vel', reliable)
    last_clock_wall = None
    last_snapshot_wall = 0.0
    last_command_sim = None
    finished = False

    def clock(message):
        nonlocal last_clock_wall
        current = message.clock.sec + message.clock.nanosec*1e-9
        if audit.clock is not None and current < audit.clock-1e-6 and audit.origin is not None:
            audit.clock_reset = True
        audit.clock = current
        last_clock_wall = time.monotonic()

    node.create_subscription(Clock, '/clock', clock, best)
    node.create_subscription(Twist, '/cmd_vel', audit.cmd, best)
    node.create_subscription(LowState, '/lowstate', audit.state, best)
    node.create_subscription(LowCmd, '/lowcmd_bare', audit.bare_command, reliable)
    node.create_subscription(LowCmd, '/lowcmd', audit.safe_command, reliable)
    node.create_subscription(Log, '/rosout', lambda m: audit.log(m.name, m.msg), best)

    def endpoints(topic, kind):
        fn = node.get_publishers_info_by_topic if kind == 'publishers' else node.get_subscriptions_info_by_topic
        return sorted(m.node_namespace.rstrip('/')+'/'+m.node_name for m in fn(topic))

    def tick():
        nonlocal last_snapshot_wall, last_command_sim, finished
        if audit.origin is None and (args.output/'arm.json').exists() and audit.clock is not None:
            audit.arm()
            print(f'ARMED at simulation time {audit.origin:.6f}', flush=True)
        if audit.origin is not None and audit.clock is not None:
            elapsed = audit.clock-audit.origin
            if last_command_sim is None or audit.clock-last_command_sim >= 0.1-1e-6:
                command = Twist()
                # Finish with a zero request even though default command_timeout_s=0.
                command.linear.x = args.speed if elapsed < args.duration-0.5 else 0.0
                publisher.publish(command)
                if command.linear.x:
                    audit.event('test_command_published')
                last_command_sim = audit.clock
            if elapsed >= args.duration or audit.clock_reset:
                finished = True
        now = time.monotonic()
        if now-last_snapshot_wall >= 0.1:
            audit.graph = {topic: {kind: endpoints(topic, kind)
                           for kind in ('publishers', 'subscribers')}
                           for topic in ('/cmd_vel', '/lowstate', '/lowcmd_bare', '/lowcmd')}
            snapshot = {'clock_s': audit.clock, 'origin_s': audit.origin,
                        'clock_age_wall_s': None if last_clock_wall is None else now-last_clock_wall,
                        'graph': audit.graph}
            write_json(args.output/'snapshot.json', snapshot)
            last_snapshot_wall = now

    node.create_timer(0.01, tick)  # Wall-clock timer: works before /clock exists.
    print('Observer started; waiting for /clock and arm.json', flush=True)
    try:
        while rclpy.ok() and not finished:
            rclpy.spin_once(node, timeout_sec=0.02)
    except KeyboardInterrupt:
        pass
    finally:
        publisher.publish(Twist())
        if audit.origin is not None:
            report = audit.report()
            write_json(args.output/'report.json', report)
            print(json.dumps(report, ensure_ascii=False, indent=2), flush=True)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
