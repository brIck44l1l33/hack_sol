import copy
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from unitree_go.msg import LowCmd, LowState

from .joint_limits import MODE_ACTIVE, STEP_LIMIT_RAD
from .validator import (
    extract_cmd_fields, validate_finite,
    clamp_q, clamp_dq, clamp_kp, clamp_kd, clamp_tau,
)
from .torque_check import compute_torques, check_torque_limits
from .collision_checker import CollisionChecker


class SafetyNode(Node):
    def __init__(self):
        super().__init__('go1_safety')

        self.declare_parameter('publish_rate_hz', 100.0)
        self.declare_parameter('input_timeout_s', 0.5)
        self.declare_parameter('hold_kp', 30.0)
        self.declare_parameter('hold_kd', 0.5)
        self.declare_parameter('model_xml_path', '')
        self.declare_parameter('pairs_csv_path', '')
        self.declare_parameter('collision_check_enabled', True)
        self.declare_parameter('torque_check_enabled', True)

        self.publish_rate = float(self.get_parameter('publish_rate_hz').value)
        self.input_timeout = float(self.get_parameter('input_timeout_s').value)
        self.hold_kp = float(self.get_parameter('hold_kp').value)
        self.hold_kd = float(self.get_parameter('hold_kd').value)
        self.torque_check_enabled = bool(self.get_parameter('torque_check_enabled').value)

        cc_enabled = bool(self.get_parameter('collision_check_enabled').value)
        model_path = self.get_parameter('model_xml_path').value
        pairs_path = self.get_parameter('pairs_csv_path').value

        if cc_enabled and model_path and pairs_path:
            self.cc = CollisionChecker(model_path, pairs_path)
            self.get_logger().info(
                f'CollisionChecker: {len(self.cc.pairs)} pairs, '
                f'joints={self.cc.joint_names}'
            )
        else:
            self.cc = None
            self.get_logger().warn(
                'Collision check disabled (missing model/pairs or flag off)'
            )

        self.last_safe_q = None
        self.last_safe_cmd = None
        self.last_input_time_sim = None
        self.last_state = None
        
        # A received desired target is not yet an accepted output command.
        # Only _publish_safe() advances last_safe_q / last_safe_cmd.
        self._desired_cmd = None
        self._has_published = False

        qos_cmd = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            depth=10,
        )
        qos_state = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            depth=1,
        )

        self.sub_cmd = self.create_subscription(
            LowCmd, '/lowcmd_bare', self.on_cmd, qos_cmd)
        self.sub_state = self.create_subscription(
            LowState, '/lowstate', self.on_state, qos_state)
        self.pub_cmd = self.create_publisher(LowCmd, '/lowcmd', qos_cmd)

        period = 1.0 / self.publish_rate
        self.timer = self.create_timer(period, self.on_timer)
        self.get_logger().info('go1_safety started')

    def _now_sim_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # ---- callbacks ----
    def on_state(self, msg: LowState):
        first = self.last_state is None
        self.last_state = msg
        if first and self.last_safe_cmd is None:
            q_m = [msg.motor_state[i].q for i in range(12)]
            if all(__import__('math').isfinite(float(v)) for v in q_m):
                self.last_safe_q = list(q_m)
                self.last_safe_cmd = self._build_hold_cmd(q_m)

    def on_cmd(self, msg: LowCmd):
        if self.last_state is None or self.last_safe_q is None:
            return

        now = self._now_sim_s()
        q, dq, kp, kd, tau, mode = extract_cmd_fields(msg.motor_cmd)
        self.last_input_time_sim = now
        if not validate_finite(q, dq, kp, kd, tau, mode):
            # Reject the whole message and stop pursuing an unpublished target.
            self._desired_cmd = None
            self.get_logger().warn('Rejected: non-finite values')
            return

        q = clamp_q(q)
        dq = clamp_dq(dq)
        kp = clamp_kp(kp)
        kd = clamp_kd(kd)
        tau = clamp_tau(tau)

        desired = copy.deepcopy(msg)
        for i in range(12):
            desired.motor_cmd[i].mode = int(mode[i])
            desired.motor_cmd[i].q = float(q[i])
            desired.motor_cmd[i].dq = float(dq[i])
            desired.motor_cmd[i].kp = float(kp[i])
            desired.motor_cmd[i].kd = float(kd[i])
            desired.motor_cmd[i].tau = float(tau[i])

        # Latest desired target wins. There is no queue and no movement here.
        # Safety acceptance occurs on the publication tick, one output step at a time.
        self._desired_cmd = desired

    # ---- timer ----
    def on_timer(self):
        if self.last_safe_cmd is None:
            return

        # Establish a published origin before making the first movement.
        if not self._has_published:
            self._publish_safe(self.last_safe_cmd)
            return

        now = self._now_sim_s()
        stream_lost = (
            self.last_input_time_sim is None
            or (now - self.last_input_time_sim) >= self.input_timeout
        )
        if stream_lost:
            # An unpublished desired target has never become an accepted target.
            # Freeze at the last accepted/published target; never jump to desire.
            self._desired_cmd = None
            self._publish_safe(self._build_hold_cmd(self.last_safe_q))
            return

        if self._desired_cmd is None:
            self._publish_safe(self.last_safe_cmd)
            return

        candidate = copy.deepcopy(self._desired_cmd)
        target_q = [candidate.motor_cmd[i].q for i in range(12)]
        delta = [target_q[i] - self.last_safe_q[i] for i in range(12)]
        max_delta = max(abs(v) for v in delta)
        # A common interpolation factor keeps the path straight in joint space.
        # Reserve 1e-6 rad for conversion to float32 in real ROS messages.
        step_limit = STEP_LIMIT_RAD - 1e-6
        scale = min(1.0, step_limit / max_delta) if max_delta else 1.0
        for i in range(12):
            candidate.motor_cmd[i].q = float(self.last_safe_q[i] + scale * delta[i])
        # Read back the values after the message setter's float32 conversion.
        q, dq, kp, kd, tau, _ = extract_cmd_fields(candidate.motor_cmd)

        if self.cc is not None and not self.cc.check_transition(self.last_safe_q, q):
            self._desired_cmd = None
            self.get_logger().warn('Rejected output step: self-collision')
            self._publish_safe(self.last_safe_cmd)
            return

        if self.torque_check_enabled:
            q_m = [self.last_state.motor_state[i].q for i in range(12)]
            dq_m = [self.last_state.motor_state[i].dq for i in range(12)]
            torques = compute_torques(q, dq, kp, kd, tau, q_m, dq_m)
            if (not all(math.isfinite(float(v)) for v in q_m + dq_m + torques)
                    or not check_torque_limits(torques)):
                self._desired_cmd = None
                self.get_logger().warn('Rejected output step: telemetry/torque limit')
                self._publish_safe(self.last_safe_cmd)
                return

        self._publish_safe(candidate)

    # ---- helpers ----
    def _publish_safe(self, cmd: LowCmd):
        # SingleThreadedExecutor: no input callback can interleave with this commit.
        self.pub_cmd.publish(cmd)
        self.last_safe_cmd = copy.deepcopy(cmd)
        self.last_safe_q = [cmd.motor_cmd[i].q for i in range(12)]
        self._has_published = True

    def _build_hold_cmd(self, q_hold) -> LowCmd:
        cmd = LowCmd()
        for i in range(12):
            cmd.motor_cmd[i].mode = MODE_ACTIVE
            cmd.motor_cmd[i].q = float(q_hold[i])
            cmd.motor_cmd[i].dq = 0.0
            cmd.motor_cmd[i].kp = self.hold_kp
            cmd.motor_cmd[i].kd = self.hold_kd
            cmd.motor_cmd[i].tau = 0.0
        for i in range(12, 20):
            cmd.motor_cmd[i].mode = 0
        return cmd


def main(args=None):
    rclpy.init(args=args)
    node = SafetyNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
