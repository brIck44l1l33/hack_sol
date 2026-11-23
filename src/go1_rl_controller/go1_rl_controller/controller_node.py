"""ROS 2 transport. The only command output is /lowcmd_bare."""
from pathlib import Path
import math

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rosgraph_msgs.msg import Clock
from unitree_go.msg import LowCmd, LowState

from .policy import OnnxPolicy, PolicyConfig, PolicyController, RobotState, projected_gravity


class ControllerNode(Node):
    def __init__(self):
        super().__init__('go1_rl_controller')
        share = Path(get_package_share_directory('go1_rl_controller'))
        defaults = {
            'model_path': str(share / 'models' / 'policy.onnx'),
            'deploy_config_path': str(share / 'config' / 'deploy.yaml'),
            'publish_rate_hz': 100.0, 'state_timeout_s': 0.2,
            'safety_feedback_timeout_s': 0.2,
            # T3 specifies no cmd_vel rate: retain the latest command by default.
            'command_timeout_s': 0.0,
            'stand_duration_s': 0.5, 'settle_duration_s': 0.25,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        p = lambda name: self.get_parameter(name).value
        self.cfg = PolicyConfig(p('deploy_config_path'))
        policy = OnnxPolicy(p('model_path'), self.cfg.observation_size)
        self.controller = PolicyController(self.cfg, policy, p('stand_duration_s'),
                                           p('settle_duration_s'))
        rate = float(p('publish_rate_hz'))
        self.state_timeout = float(p('state_timeout_s'))
        self.safety_feedback_timeout = float(p('safety_feedback_timeout_s'))
        self.command_timeout = float(p('command_timeout_s'))
        if (not math.isfinite(rate) or rate < 1/self.cfg.step_dt
                or not math.isfinite(self.state_timeout) or self.state_timeout <= 0
                or not math.isfinite(self.safety_feedback_timeout) or self.safety_feedback_timeout <= 0
                or not math.isfinite(self.command_timeout) or self.command_timeout < 0):
            raise ValueError('Invalid publish rate or timeout parameters')
        self.state = None
        self.state_received_at = None
        self.safety_received_at = None
        self.command = np.zeros(3, dtype=np.float32)
        self.command_received_at = None
        self.previous_clock = None
        self.fault = False
        self.warning_active = False
        self.last_phase = None
        self.last_torque_warning = None
        cmd_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.VOLATILE)
        state_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                               durability=DurabilityPolicy.VOLATILE)
        self.publisher = self.create_publisher(LowCmd, '/lowcmd_bare', cmd_qos)
        self.create_subscription(LowState, '/lowstate', self.on_state, state_qos)
        self.create_subscription(LowCmd, '/lowcmd', self.on_safe_command, cmd_qos)
        self.create_subscription(Twist, '/cmd_vel', self.on_command, state_qos)
        self.create_subscription(Clock, '/clock', self.on_clock, state_qos)
        self.timer = self.create_timer(1.0/rate, self.on_timer)
        self.get_logger().info(
            f'CPU policy ready: {self.cfg.observation_size} observations, '
            f'12 actions, {1/self.cfg.step_dt:.1f} Hz policy, {rate:.1f} Hz output; '
            f'model={p("model_path")}')

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_clock(self, msg):
        now = msg.clock.sec + msg.clock.nanosec * 1e-9
        if self.previous_clock is not None and now < self.previous_clock - 1e-8:
            self.controller.reset()
            self.state = None
            self.state_received_at = None
            self.safety_received_at = None
            self.command.fill(0)
            self.command_received_at = None
            self.fault = False
            self.warning_active = False
            self.last_phase = None
            self.last_torque_warning = None
            self.timer.reset()
            self.get_logger().info('Simulation clock reset; cleared policy state')
        self.previous_clock = now

    def on_state(self, msg):
        try:
            state = RobotState(
                np.array([m.q for m in msg.motor_state[:12]]),
                np.array([m.dq for m in msg.motor_state[:12]]),
                np.array(msg.imu_state.quaternion),
                np.array(msg.imu_state.gyroscope),
            ).validated()
            projected_gravity(state.quaternion)
        except (ValueError, TypeError, OverflowError):
            self.state = None
            return
        first_state = self.state_received_at is None or self.state_received_at <= 0
        self.state = state
        self.state_received_at = self.now_s()
        if first_state:
            self.get_logger().info(
                f'T3 state received: sim_time_s={self.state_received_at:.9f}')

    def on_safe_command(self, msg):
        try:
            motors = msg.motor_cmd[:12]
            if len(motors) != 12 or any(m.mode != 0x0A for m in motors):
                raise ValueError('Expected 12 active Safety outputs')
            values = np.array([[m.q, m.dq, m.kp, m.kd, m.tau] for m in motors])
            if not np.isfinite(values).all():
                raise ValueError('Non-finite Safety output')
            self.controller.confirm_target(values[:, 0])
        except (ValueError, TypeError, OverflowError):
            self.safety_received_at = None
            return
        self.safety_received_at = self.now_s()

    def on_command(self, msg):
        values = np.array([msg.linear.x, msg.linear.y, msg.angular.z], dtype=np.float32)
        if not np.isfinite(values).all():
            values.fill(0)
            self.get_logger().warning('Invalid cmd_vel; requested zero velocity')
        command_changed = not np.array_equal(values, self.command)
        self.command = values
        self.command_received_at = self.now_s()
        if command_changed or not getattr(self, '_t3_command_trace_logged', False):
            self.get_logger().info(
                f'T3 command received: sim_time_s={self.command_received_at:.9f}; '
                f'vx={float(values[0]):.6f}; vy={float(values[1]):.6f}; '
                f'wz={float(values[2]):.6f}')
            self._t3_command_trace_logged = self.command_received_at > 0

    def on_timer(self):
        now = self.now_s()
        if self.fault:
            return
        if (self.state is None or self.state_received_at is None
                or now - self.state_received_at > self.state_timeout
                or now < self.state_received_at
                or self.safety_received_at is None
                or now - self.safety_received_at > self.safety_feedback_timeout
                or now < self.safety_received_at):
            if not self.warning_active:
                self.get_logger().warning('Waiting for valid, fresh /lowstate and Safety /lowcmd')
                self.warning_active = True
            # Safety Block continues output and enters its hold after timeout.
            return
        if self.warning_active:
            if self.controller.started_at is not None:
                self.controller.history.reset()
                self.controller.last_action.fill(0)
            self.warning_active = False
        command = self.command.copy()
        if (self.command_timeout > 0 and self.command_received_at is not None
                and now - self.command_received_at >= self.command_timeout):
            command.fill(0)
        try:
            q = self.controller.update(now, self.state, command)
            msg = LowCmd()
            msg.head = [0xFE, 0xEF]
            msg.level_flag = 0xFF
            for i in range(12):
                motor = msg.motor_cmd[i]
                motor.mode = 0x0A
                motor.q = float(q[i])
                motor.dq = 0.0
                motor.kp = float(self.cfg.kp[i])
                motor.kd = float(self.cfg.kd[i])
                motor.tau = 0.0
            self.publisher.publish(msg)  # Slots 12..19 remain zero/inactive.
        except Exception as exc:
            self.fault = True
            self.get_logger().error(
                f'Controller stopped publishing after error: {exc}; '
                'Safety Block will retain its last safe target')
            return
        if self.controller.phase != self.last_phase:
            # T3 startup trace v1: time is from the controller's ROS clock.
            self.get_logger().info(
                f'Controller phase: {self.controller.phase}; sim_time_s={now:.9f}; '
                f'controller_elapsed_s={now - self.controller.started_at:.9f}')
            self.last_phase = self.controller.phase
        if (self.controller.torque_rejected and
                (self.last_torque_warning is None or now - self.last_torque_warning >= 1.0)):
            self.get_logger().warning(
                'Policy target rejected by local torque check; retaining last Safety target')
            self.last_torque_warning = now


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ControllerNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
