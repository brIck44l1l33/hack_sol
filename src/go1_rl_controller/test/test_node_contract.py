"""Transport contract with lightweight message/node doubles, without ROS/DDS."""
import importlib
from pathlib import Path
import sys
import types

import numpy as np
import pytest

PACKAGE = Path(__file__).resolve().parents[1]


def ns(**kwargs):
    return types.SimpleNamespace(**kwargs)


@pytest.fixture
def node(monkeypatch):
    class LowCmd:
        def __init__(self):
            self.head = [0, 0]
            self.level_flag = 0
            self.motor_cmd = [ns(mode=0, q=0., dq=0., kp=0., kd=0., tau=0.) for _ in range(20)]

    class Node:
        def __init__(self, name):
            self.parameters = {}
            self.seconds = 0.0
            self.publications = []
            self.subscriptions = []
            self.logs = []
            self.timer_resets = 0
        def declare_parameter(self, name, value):
            self.parameters[name] = value
        def get_parameter(self, name):
            return ns(value=self.parameters[name])
        def get_clock(self):
            return ns(now=lambda: ns(nanoseconds=int(self.seconds*1e9)))
        def get_logger(self):
            return ns(info=self.logs.append, warning=self.logs.append,
                      warn=self.logs.append, error=self.logs.append)
        def create_publisher(self, msgtype, topic, qos):
            def publish(msg):
                self.publications.append((topic, msg))
            return ns(publish=publish)
        def create_subscription(self, msgtype, topic, callback, qos):
            self.subscriptions.append((topic, callback, qos))
        def create_timer(self, period, callback):
            def reset():
                self.timer_resets += 1
            return ns(period=period, callback=callback, reset=reset)

    def module(name, **members):
        mod = types.ModuleType(name)
        mod.__dict__.update(members)
        monkeypatch.setitem(sys.modules, name, mod)
    module('rclpy')
    module('rclpy.node', Node=Node)
    module('rclpy.qos', QoSProfile=lambda **kw: ns(**kw),
           ReliabilityPolicy=ns(RELIABLE=1, BEST_EFFORT=2),
           DurabilityPolicy=ns(VOLATILE=1))
    module('ament_index_python')
    module('ament_index_python.packages', get_package_share_directory=lambda _: str(PACKAGE))
    module('geometry_msgs')
    module('geometry_msgs.msg', Twist=object)
    module('rosgraph_msgs')
    module('rosgraph_msgs.msg', Clock=object)
    module('unitree_go')
    module('unitree_go.msg', LowCmd=LowCmd, LowState=object)
    sys.modules.pop('go1_rl_controller.controller_node', None)
    sys.modules.pop('go1_safety.safety_node', None)
    mod = importlib.import_module('go1_rl_controller.controller_node')
    instance = mod.ControllerNode()
    yield instance
    sys.modules.pop('go1_rl_controller.controller_node', None)
    sys.modules.pop('go1_safety.safety_node', None)


def telemetry(node):
    return ns(
        motor_state=[ns(q=float(q), dq=0.) for q in node.cfg.default_q] +
                    [ns(q=float('nan'), dq=float('nan')) for _ in range(8)],
        imu_state=ns(quaternion=[1., 0., 0., 0.], gyroscope=[0., 0., 0.]))


def velocity(x):
    return ns(linear=ns(x=x, y=0.), angular=ns(z=0.))


def safe_feedback(node, q=None):
    if q is None:
        q = node.cfg.default_q
    return ns(motor_cmd=[ns(mode=10, q=float(x), dq=0., kp=100., kd=0., tau=0.)
                         for x in q] +
                        [ns(mode=0, q=0., dq=0., kp=0., kd=0., tau=0.) for _ in range(8)])


def feed(node):
    node.on_state(telemetry(node))
    node.on_safe_command(safe_feedback(node))


def test_lowcmd_bare_message_contract_and_stale_state(node):
    node.on_timer()
    assert not node.publications  # No blind command before telemetry.
    feed(node)
    node.on_timer()
    topic, msg = node.publications[-1]
    assert topic == '/lowcmd_bare'
    assert len(msg.motor_cmd) == 20
    for i, motor in enumerate(msg.motor_cmd[:12]):
        assert motor.mode == 10
        assert motor.q == float(node.cfg.default_q[i])
        assert motor.kp == 100 and motor.kd == 0
        assert motor.dq == motor.tau == 0
    assert all(m.mode == 0 and m.kp == 0 for m in msg.motor_cmd[12:])
    assert {x[0] for x in node.subscriptions} == {'/clock', '/cmd_vel', '/lowstate', '/lowcmd'}
    node.seconds = 0.21
    node.on_timer()
    assert len(node.publications) == 1


def test_invalid_telemetry_suspends_commands(node):
    feed(node)
    node.on_timer()
    invalid = telemetry(node)
    invalid.imu_state.quaternion = [0., 0., 0., 0.]
    node.on_state(invalid)
    node.seconds = 0.01
    node.on_timer()
    assert len(node.publications) == 1


def test_command_retained_by_default_and_optional_timeout(node):
    node.controller.stand_duration = node.controller.settle_duration = 0
    feed(node)
    node.on_command(velocity(0.3))
    node.on_timer()
    node.seconds = 2
    feed(node)
    node.on_timer()
    np.testing.assert_allclose(node.controller.history.buffers['velocity_commands'][-1], [0.3, 0, 0])
    node.command_timeout = 0.5
    node.seconds = 2.02
    feed(node)
    node.on_timer()
    np.testing.assert_allclose(node.controller.history.buffers['velocity_commands'][-1], [0, 0, 0])
    node.on_command(velocity(float('nan')))
    np.testing.assert_array_equal(node.command, [0, 0, 0])


def test_inference_failure_latches_until_clock_reset(node):
    node.controller.stand_duration = node.controller.settle_duration = 0
    node.controller.policy = lambda obs: np.full(12, np.inf)
    feed(node)
    node.on_timer()
    assert node.fault and not node.publications
    node.on_clock(ns(clock=ns(sec=2, nanosec=0)))
    node.on_clock(ns(clock=ns(sec=0, nanosec=0)))
    assert not node.fault and node.state is None
    assert node.timer_resets == 1
    assert node.controller.started_at is None
    assert node.controller.accepted_target is None
    assert node.safety_received_at is None
    np.testing.assert_array_equal(node.command, [0, 0, 0])


def test_no_publication_before_safety_feedback_or_after_it_becomes_stale(node):
    node.on_state(telemetry(node))
    node.on_timer()
    assert not node.publications
    node.on_safe_command(safe_feedback(node))
    node.on_timer()
    assert len(node.publications) == 1
    node.seconds = 0.21
    node.on_state(telemetry(node))  # Telemetry is fresh, Safety feedback is not.
    node.on_timer()
    assert len(node.publications) == 1


@pytest.mark.parametrize('bad', ['mode', 'nan', 'out_of_bounds'])
def test_invalid_safety_feedback_suspends_controller(node, bad):
    feed(node)
    node.on_timer()
    msg = safe_feedback(node)
    if bad == 'mode':
        msg.motor_cmd[0].mode = 0
    elif bad == 'nan':
        msg.motor_cmd[0].tau = np.nan
    else:
        msg.motor_cmd[0].q = 1.0
    node.on_safe_command(msg)
    node.seconds = 0.02
    node.on_state(telemetry(node))
    node.on_timer()
    assert node.safety_received_at is None
    assert len(node.publications) == 1


def test_safety_feedback_changes_reference_only_after_acceptance(node):
    node.controller.stand_duration = node.controller.settle_duration = 0
    node.controller.policy = lambda obs: np.ones(12, dtype=np.float32)
    feed(node)
    node.on_timer()
    first = np.array([m.q for m in node.publications[-1][1].motor_cmd[:12]])
    node.seconds = 0.02
    feed(node)  # Safety still publishes the previous confirmed target.
    node.on_timer()
    again = np.array([m.q for m in node.publications[-1][1].motor_cmd[:12]])
    np.testing.assert_array_equal(first, again)
    node.seconds = 0.04
    node.on_state(telemetry(node))
    node.on_safe_command(safe_feedback(node, first))
    node.on_timer()
    next_q = np.array([m.q for m in node.publications[-1][1].motor_cmd[:12]])
    assert np.max(np.abs(next_q - first)) > 0.08


def test_actual_safety_callbacks_reject_then_accept_without_target_drift(node):
    # Use the real SafetyNode handlers/validators; only ROS transport is doubled.
    from go1_safety.safety_node import SafetyNode
    safety = SafetyNode()
    safety.cc = None  # Collision sweeps are exercised by the separate MuJoCo probe.
    node.controller.stand_duration = node.controller.settle_duration = 0
    node.controller.policy = lambda obs: np.ones(12, dtype=np.float32)
    safety.on_state(telemetry(node))
    safety.on_timer()
    node.on_state(telemetry(node))
    node.on_safe_command(safety.publications[-1][1])
    node.on_timer()
    first_request = node.publications[-1][1]
    # Newer state at Safety makes this request exceed one motor's torque limit.
    shifted = telemetry(node)
    shifted.motor_state[0].q -= 0.3
    safety.on_state(shifted)
    safety.on_cmd(first_request)
    safety.on_timer()
    assert any('torque limit' in x for x in safety.logs)
    np.testing.assert_allclose(safety.last_safe_q, node.cfg.default_q)
    node.seconds = safety.seconds = 0.02
    node.on_state(telemetry(node))
    node.on_safe_command(safety.publications[-1][1])
    node.on_timer()
    again = node.publications[-1][1]
    np.testing.assert_array_equal([m.q for m in first_request.motor_cmd[:12]],
                                  [m.q for m in again.motor_cmd[:12]])
    safety.on_state(telemetry(node))
    safety.on_cmd(again)
    safety.on_timer()
    node.seconds = safety.seconds = 0.04
    node.on_state(telemetry(node))
    node.on_safe_command(safety.publications[-1][1])
    node.on_timer()
    next_q = np.array([m.q for m in node.publications[-1][1].motor_cmd[:12]])
    accepted = np.array([m.q for m in again.motor_cmd[:12]])
    assert 0.08 < np.max(np.abs(next_q-accepted)) < np.deg2rad(5)
