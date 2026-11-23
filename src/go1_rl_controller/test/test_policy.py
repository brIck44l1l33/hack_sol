from pathlib import Path
import math

import numpy as np
import pytest
import yaml

from go1_rl_controller.policy import (
    DeployLoader, ObservationHistory, OnnxPolicy, PolicyConfig, PolicyController,
    Q_MIN, Q_MAX, RobotState, projected_gravity,
)

PACKAGE = Path(__file__).resolve().parents[1]


@pytest.fixture
def cfg():
    return PolicyConfig(PACKAGE / 'config/deploy.yaml')


def state(cfg):
    return RobotState(cfg.default_q.copy(), np.zeros(12), np.array([1, 0, 0, 0]),
                      np.zeros(3))


def test_real_export_loads_and_runs_on_cpu(cfg):
    policy = OnnxPolicy(PACKAGE / 'models/policy.onnx', cfg.observation_size)
    obs = ObservationHistory(cfg).build(state(cfg), [0.3, 0, 0], np.zeros(12))
    assert obs.shape == (1, 225)
    assert policy(obs).shape == (12,)
    assert policy.session.get_providers() == ['CPUExecutionProvider']
    np.testing.assert_array_equal(policy(obs), policy(obs))


def test_observation_joint_order_is_separate_from_action_order(cfg):
    s = state(cfg)
    s.q += np.arange(12, dtype=np.float32) / 100
    s.dq = np.arange(12)
    obs = ObservationHistory(cfg).build(s, [0.3, 0, 0], np.arange(12))[0]
    np.testing.assert_allclose(obs[45:57],
        np.arange(12)[[0, 3, 6, 9, 1, 4, 7, 10, 2, 5, 8, 11]] / 100, atol=1e-7)
    np.testing.assert_allclose(obs[105:117],
        np.arange(12)[[0, 3, 6, 9, 1, 4, 7, 10, 2, 5, 8, 11]] * 0.05)
    np.testing.assert_array_equal(obs[165:177], np.arange(12))
    np.testing.assert_array_equal(cfg.action_to_sdk, np.arange(12))


def test_history_is_per_term_oldest_first_with_first_sample_padding(cfg):
    history = ObservationHistory(cfg)
    s = state(cfg)
    a = history.build(s, [0.1, 0, 0], np.zeros(12))[0]
    np.testing.assert_allclose(a[30:45].reshape(5, 3)[:, 0], [0.1]*5)
    b = history.build(s, [0.2, 0, 0], np.ones(12))[0]
    np.testing.assert_allclose(b[30:45].reshape(5, 3)[:, 0], [0.1]*4+[0.2])
    np.testing.assert_array_equal(b[165:225].reshape(5, 12)[-1], np.ones(12))
    history.reset()
    c = history.build(s, [0.4, 0, 0], np.zeros(12))[0]
    np.testing.assert_allclose(c[30:45].reshape(5, 3)[:, 0], [0.4]*5)


def test_clip_precedes_scale(cfg):
    s = state(cfg)
    s.gyro[:] = [1000, -1000, 1]
    obs = ObservationHistory(cfg).build(s, [0, 0, 0], np.zeros(12))[0]
    np.testing.assert_allclose(obs[:3], [20, -20, 0.2])


@pytest.mark.parametrize('quaternion,expected', [
    ([1, 0, 0, 0], [0, 0, -1]),
    ([math.sqrt(0.5), math.sqrt(0.5), 0, 0], [0, -1, 0]),
    ([math.sqrt(0.5), 0, math.sqrt(0.5), 0], [1, 0, 0]),
    ([0, 0, 0, 2], [0, 0, -1]),
])
def test_gravity_quaternion_convention(quaternion, expected):
    np.testing.assert_allclose(projected_gravity(quaternion), expected, atol=1e-6)


@pytest.mark.parametrize('bad', [[0, 0, 0, 0], [float('nan'), 0, 0, 0]])
def test_invalid_quaternion_rejected(bad):
    with pytest.raises(ValueError):
        projected_gravity(bad)


def test_raw_action_history_and_filter_match_training(cfg):
    captured = []
    def actor(obs):
        captured.append(obs.copy())
        return np.full(12, 4.0)
    controller = PolicyController(cfg, actor, 0, 0)
    start = state(cfg)
    target = controller.update(1.0, start, [100, 100, 100])
    goal = np.clip(cfg.offset + 4*cfg.scale, cfg.target_lower, cfg.target_upper)
    expected = cfg.default_q + np.clip(goal - cfg.default_q, -cfg.target_step, cfg.target_step)
    np.testing.assert_allclose(target, expected)
    assert np.max(np.abs(target - cfg.default_q)) < math.radians(5)
    controller.update(1.02, start, [0.3, 0, 0])
    np.testing.assert_array_equal(captured[1][0, 213:225], np.full(12, 4))
    np.testing.assert_allclose(captured[0][0, 42:45], [0.7, 0.24, 1])


def test_startup_is_smooth_and_policy_not_run_twice_per_tick(cfg):
    actor = lambda obs: np.zeros(12)
    controller = PolicyController(cfg, actor)
    s = state(cfg)
    s.q = np.array([0, 0.9, -1.8] * 4, dtype=np.float32)
    previous = s.q.copy()
    for i in range(101):
        controller.confirm_target(previous)
        q = controller.update(i*0.01, s, [0.3, 0, 0])
        assert np.isfinite(q).all()
        assert np.all(q >= Q_MIN) and np.all(q <= Q_MAX)
        assert np.max(np.abs(q - previous)) <= cfg.max_delta + 1e-6
        previous = q
    assert 12 <= controller.inference_count <= 14  # starts after 0.75 s
    controller.update(0.0, s, [0, 0, 0])
    assert controller.inference_count == 0
    assert not controller.history.buffers


def test_v6_config_accepts_full_t2_limits_infinity_and_exact_five_degrees(cfg):
    assert math.isinf(cfg.raw_clip) and cfg.raw_clip > 0
    assert cfg.max_delta == math.radians(5)
    assert cfg.float_guard == 1e-6
    assert cfg.check_torques
    assert np.all(cfg.target_lower.astype(np.float64) > Q_MIN[cfg.action_to_sdk])
    assert np.all(cfg.target_upper.astype(np.float64) < Q_MAX[cfg.action_to_sdk])


def test_unclipped_action_can_exceed_old_one_unit_envelope(cfg):
    # Small enough to avoid step limiting; should still differ from clipping to 1.
    cfg.check_torques = False
    cfg.scale = np.full(12, 0.01, dtype=np.float32)
    controller = PolicyController(cfg, lambda obs: np.full(12, 2.0), 0, 0)
    result = controller.update(0, state(cfg), [0, 0, 0])
    np.testing.assert_allclose(result, cfg.default_q + 0.02, atol=1e-7)


def test_rejected_request_never_advances_accepted_target(cfg):
    cfg.check_torques = False
    controller = PolicyController(cfg, lambda obs: np.full(12, 3.0), 0, 0)
    measured = state(cfg)
    first = controller.update(0, measured, [0.3, 0, 0])
    assert not np.array_equal(first, cfg.default_q)
    # Safety rejects the entire first request and republishes its OLD target.
    controller.confirm_target(cfg.default_q)
    again = controller.update(0.02, measured, [0.3, 0, 0])
    np.testing.assert_array_equal(again, first)
    # Once Safety accepts a target the next policy tick may advance from it.
    controller.confirm_target(first)
    next_q = controller.update(0.04, measured, [0.3, 0, 0])
    assert np.max(np.abs(next_q - first)) > 0.08
    assert np.max(np.abs(next_q - first)) < math.radians(5)


def test_single_motor_torque_failure_holds_whole_confirmed_target(cfg):
    controller = PolicyController(cfg, lambda obs: np.ones(12), 0, 0)
    measured = state(cfg)
    measured.q[0] -= 0.3
    controller.confirm_target(cfg.default_q)
    result = controller.update(0, measured, [0.3, 0, 0])
    np.testing.assert_array_equal(result, cfg.default_q)
    np.testing.assert_array_equal(controller.last_action, np.ones(12))
    assert controller.torque_rejected and controller.torque_reject_count == 1
    measured = state(cfg)
    result = controller.update(0.02, measured, [0.3, 0, 0])
    assert not controller.torque_rejected
    assert np.max(np.abs(result - cfg.default_q)) > 0.08


def test_full_range_candidates_respect_strict_t2_double_precision_limits(cfg):
    cfg.check_torques = False
    rng = np.random.default_rng(17)
    for _ in range(300):
        previous = rng.uniform(cfg.target_lower, cfg.target_upper).astype(np.float32)
        actor_output = rng.uniform(-1000, 1000, 12).astype(np.float32)
        controller = PolicyController(cfg, lambda obs: actor_output, 0, 0)
        controller.confirm_target(previous)
        s = state(cfg)
        s.q = previous
        result = controller.update(0, s, [0.6, 0, 0])
        assert np.all(result.astype(np.float64) >= Q_MIN)
        assert np.all(result.astype(np.float64) <= Q_MAX)
        assert np.max(np.abs(result.astype(np.float64) - previous)) < math.radians(5)
        expected_goal = np.clip(cfg.offset + cfg.scale*actor_output, cfg.target_lower, cfg.target_upper)
        expected = previous + np.clip(expected_goal-previous, -cfg.target_step, cfg.target_step)
        np.testing.assert_array_equal(result, expected)


def test_legacy_deploy_still_supports_finite_action_clipping():
    cfg = PolicyConfig(PACKAGE / 'test/fixtures/deploy_legacy.yaml')
    cfg.scale = np.full(12, 0.01, dtype=np.float32)
    controller = PolicyController(cfg, lambda obs: np.full(12, 2.0), 0, 0)
    result = controller.update(0, state(cfg), [0, 0, 0])
    np.testing.assert_allclose(result, cfg.default_q + 0.01, atol=1e-7)


@pytest.mark.parametrize('field,value', [
    ('raw_action_clip', float('nan')), ('raw_action_clip', float('-inf')),
    ('raw_action_clip', 0), ('max_delta_rad', float('inf')),
    ('float_guard_rad', 0), ('float_guard_rad', -1e-6),
    ('float_guard_rad', float('nan')), ('check_torques', 'false'),
    ('torque_limits_nm', [1000]*12),
])
def test_invalid_safety_config_rejected(tmp_path, field, value):
    data = yaml.safe_load((PACKAGE / 'config/deploy.yaml').read_text())
    data['actions']['JointPositionAction'][field] = value
    path = tmp_path / 'invalid.yaml'
    path.write_text(yaml.safe_dump(data, sort_keys=False))
    with pytest.raises(ValueError):
        PolicyConfig(path)


def test_no_catch_up_inferences_after_time_jump(cfg):
    controller = PolicyController(cfg, lambda obs: np.zeros(12), 0, 0)
    controller.update(0, state(cfg), [0, 0, 0])
    controller.update(10, state(cfg), [0, 0, 0])
    assert controller.inference_count == 2


def test_nonfinite_actor_output_does_not_change_last_target(cfg):
    controller = PolicyController(cfg, lambda obs: np.full(12, np.nan), 0, 0)
    with pytest.raises(ValueError):
        controller.update(0, state(cfg), [0, 0, 0])
    np.testing.assert_array_equal(controller.target, cfg.default_q)
    assert controller.inference_count == 0


@pytest.mark.parametrize('mutation', ['permutation', 'action_ids', 'term_order', 'step'])
def test_mismatched_deploy_contract_rejected(tmp_path, mutation):
    with (PACKAGE / 'config/deploy.yaml').open() as f:
        data = yaml.load(f, Loader=DeployLoader)
    if mutation == 'permutation':
        data['joint_ids_map'] = [0]*12
    elif mutation == 'action_ids':
        data['actions']['JointPositionAction']['joint_ids'] = list(range(12))
    elif mutation == 'term_order':
        data['observations'] = dict(reversed(list(data['observations'].items())))
    else:
        data['actions']['JointPositionAction']['max_delta_rad'] = math.radians(6)
    path = tmp_path / 'deploy.yaml'
    path.write_text(yaml.safe_dump(data, sort_keys=False))
    with pytest.raises(ValueError):
        PolicyConfig(path)


def test_export_normalization_and_mlp_against_numpy_reference(cfg):
    # Independent check of embedded normalization and ELU; no PyTorch at runtime.
    onnx = pytest.importorskip('onnx')
    model = onnx.load(str(PACKAGE / 'models/policy.onnx'))
    weights = {x.name: onnx.numpy_helper.to_array(x) for x in model.graph.initializer}
    policy = OnnxPolicy(PACKAGE / 'models/policy.onnx', cfg.observation_size)
    rng = np.random.default_rng(42)
    for _ in range(5):
        obs = rng.normal(0, 0.1, (1, 225)).astype(np.float32)
        x = (obs - weights['normalizer._mean']) / weights['onnx::Div_20']
        for layer in (0, 2, 4):
            x = x @ weights[f'actor.{layer}.weight'].T + weights[f'actor.{layer}.bias']
            if layer != 4:
                x = np.where(x >= 0, x, np.expm1(x))
        np.testing.assert_allclose(policy(obs), x[0], atol=3e-5, rtol=2e-5)
