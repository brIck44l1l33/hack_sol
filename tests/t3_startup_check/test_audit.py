import unittest
from types import SimpleNamespace as NS

from enable_trace import instrument
from monitor import Audit
from run import evaluate


def command(kp=100.0, q=0.0):
    return NS(motor_cmd=[NS(mode=10, q=q if i % 3 != 2 else -1.7,
                           dq=0., kp=kp, kd=0., tau=0.) for i in range(20)])


def state(q=0.0, torque=0.0):
    return NS(motor_state=[NS(mode=10, q=q, tau_est=torque) for _ in range(20)])


def graph():
    return {
        '/cmd_vel': {'publishers': ['/t3_startup_audit'], 'subscribers': ['/go1_rl_controller']},
        '/lowstate': {'publishers': ['/go1_mujoco'], 'subscribers': ['/go1_rl_controller', '/go1_safety']},
        '/lowcmd_bare': {'publishers': ['/go1_rl_controller'], 'subscribers': ['/go1_safety']},
        '/lowcmd': {'publishers': ['/go1_safety'], 'subscribers': ['/go1_mujoco', '/go1_rl_controller']},
    }


class AuditTest(unittest.TestCase):
    def audit(self):
        a = Audit(0.3, 8, 1.5)
        a.clock = 10.0
        a.arm()
        a.graph = graph()
        return a

    def complete(self):
        a = self.audit()
        a.clock = 10.05
        a.state(state())
        a.log('go1_rl_controller', 'T3 state received: sim_time_s=10.100000000')
        a.log('go1_rl_controller', 'T3 command received: sim_time_s=10.200000000; vx=0.300000; vy=0; wz=0')
        a.clock = 10.5
        a.safe_command(command(kp=30))  # An initial hold is not a policy request.
        a.clock = 10.7
        a.bare_command(command())
        a.clock = 10.72
        a.safe_command(command())
        a.clock = 11.2  # Log delivery is delayed; internal time must be used.
        a.log('go1_rl_controller', 'Controller phase: policy; sim_time_s=10.800000000; controller_elapsed_s=0.760000000')
        a.state(state(q=0.02, torque=2.0))
        return a

    def test_deadline_uses_internal_sim_time_and_explicit_origin(self):
        report = evaluate(self.complete().report())
        self.assertEqual(report['policy_startup_s'], 0.8)
        self.assertTrue(report['local_integration_pass'])

    def test_initial_safety_hold_does_not_count_as_policy_ready(self):
        a = self.audit()
        a.safe_command(command(kp=30))
        a.state(state(q=0.02, torque=2))
        report = evaluate(a.report())
        self.assertEqual(report['policy_startup_status'], 'NOT_OBSERVED')
        self.assertNotIn('actuator_response_observed', report['events_since_origin_s'])
        self.assertFalse(report['local_integration_pass'])

    def test_old_log_is_not_treated_as_exact_timestamp(self):
        a = self.audit()
        a.log('go1_rl_controller', 'Controller phase: policy')
        self.assertTrue(a.uninstrumented_policy_log)
        self.assertNotIn('policy_enabled', a.events)

    def test_logs_before_origin_or_from_another_node_are_ignored(self):
        a = self.audit()
        a.log('go1_rl_controller', 'Controller phase: policy; sim_time_s=9.9')
        a.log('other', 'Controller phase: policy; sim_time_s=10.1')
        self.assertNotIn('policy_enabled', a.events)

    def test_late_policy_fails_local_deadline(self):
        a = self.complete()
        a.events['policy_enabled'] = 12
        report = evaluate(a.report())
        self.assertEqual(report['policy_startup_status'], 'LATE_LOCAL')
        self.assertFalse(report['local_integration_pass'])

    def test_topic_callback_order_is_not_assumed_to_be_causal(self):
        a = self.audit()
        a.clock = 10.1
        a.safe_command(command())
        a.clock = 10.12
        a.bare_command(command())
        self.assertIn('matched_safe_output', a.events)

    def test_multiple_publishers_or_missing_graph_link_fail(self):
        a = self.complete()
        a.graph['/lowcmd']['publishers'].append('/go1_safety')
        self.assertFalse(evaluate(a.report())['local_integration_pass'])
        a = self.complete()
        a.graph['/lowcmd']['subscribers'] = ['/go1_rl_controller']
        self.assertFalse(evaluate(a.report())['local_integration_pass'])

    def test_invalid_safe_output_fails(self):
        a = self.complete()
        bad = command()
        bad.motor_cmd[0].q = float('nan')
        a.safe_command(bad)
        self.assertFalse(evaluate(a.report())['local_integration_pass'])

    def test_wrong_command_speed_is_not_confirmed(self):
        a = self.audit()
        a.log('go1_rl_controller', 'T3 command received: sim_time_s=10.1; vx=0.600000')
        self.assertNotIn('controller_received_command', a.events)


class TraceTest(unittest.TestCase):
    def source(self):
        return '''class Node:
    def state(self):
        self.state = state
        self.state_received_at = self.now_s()
    def command(self):
        self.command = values
        self.command_received_at = self.now_s()
    def timer(self):
        if True:
            self.get_logger().info(f'Controller phase: {self.controller.phase}')
'''

    def test_trace_insertion_is_compilable_and_idempotent(self):
        text = instrument(self.source())
        self.assertIn('T3 state received:', text)
        self.assertIn('T3 command received:', text)
        self.assertIn('controller_elapsed_s=', text)
        self.assertEqual(instrument(text), text)

    def test_unexpected_controller_is_not_modified(self):
        with self.assertRaises(ValueError):
            instrument('class Different: pass')


if __name__ == '__main__':
    unittest.main()
