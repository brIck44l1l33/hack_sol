"""Policy contract and inference, independent of ROS and Isaac Lab.

All measured/commanded joint vectors use SDK order. Observation joint vectors
use deploy.yaml's joint_ids_map; last_action stays in actor output order.
"""

from dataclasses import dataclass
from pathlib import Path
import math

import numpy as np
import yaml

SDK_JOINTS = tuple(
    f'{leg}_{kind}_joint'
    for leg in ('FR', 'FL', 'RR', 'RL')
    for kind in ('hip', 'thigh', 'calf')
)
TERM_DIMS = {
    'base_ang_vel': 3, 'projected_gravity': 3, 'velocity_commands': 3,
    'joint_pos_rel': 12, 'joint_vel_rel': 12, 'last_action': 12,
}
Q_MIN = np.array([-0.863, -0.686, -2.818] * 4)
Q_MAX = np.array([0.863, 4.501, -0.888] * 4)


class DeployLoader(yaml.SafeLoader):
    """Accept only the harmless tuple tag emitted by the training exporter."""


DeployLoader.add_constructor(
    'tag:yaml.org,2002:python/tuple',
    lambda loader, node: tuple(loader.construct_sequence(node)),
)


def vector(value, size, name):
    result = np.asarray(value, dtype=np.float32)
    if result.shape != (size,) or not np.isfinite(result).all():
        raise ValueError(f'{name} must contain {size} finite numbers')
    return result


def permutation(value, name):
    value = list(value)
    if len(value) != 12 or any(type(x) is not int for x in value):
        raise ValueError(f'{name} must be an integer permutation of 0..11')
    if sorted(value) != list(range(12)):
        raise ValueError(f'{name} must be a permutation of 0..11')
    return np.array(value, dtype=int)


class PolicyConfig:
    def __init__(self, path):
        with Path(path).open(encoding='utf-8') as stream:
            cfg = yaml.load(stream, Loader=DeployLoader)
        self.observation_to_sdk = permutation(cfg['joint_ids_map'], 'joint_ids_map')
        self.step_dt = float(cfg['step_dt'])
        if not math.isfinite(self.step_dt) or self.step_dt <= 0:
            raise ValueError('step_dt must be positive and finite')
        self.kp = vector(cfg['stiffness'], 12, 'stiffness')
        self.kd = vector(cfg['damping'], 12, 'damping')
        if np.any(self.kp < 0) or np.any(self.kd < 0):
            raise ValueError('PD gains must be nonnegative')
        self.default_q = np.zeros(12, dtype=np.float32)
        self.default_q[self.observation_to_sdk] = vector(
            cfg['default_joint_pos'], 12, 'default_joint_pos')
        actions = cfg['actions']
        if list(actions) != ['JointPositionAction']:
            raise ValueError('Expected exactly one JointPositionAction term')
        action = actions['JointPositionAction']
        names = action['joint_names']
        if len(names) != 12 or set(names) != set(SDK_JOINTS):
            raise ValueError('Action joint_names must list the 12 Go1 SDK joints')
        self.action_to_sdk = np.array([SDK_JOINTS.index(n) for n in names])
        ids = action.get('joint_ids')
        if ids is not None:
            ids = permutation(ids, 'action joint_ids')
            if not np.array_equal(self.observation_to_sdk[ids], self.action_to_sdk):
                raise ValueError('Action joint_ids contradict joint_names/joint_ids_map')
        if action.get('clip') is not None:
            raise ValueError('Only the raw_action_clip action contract is supported')
        self.scale = vector(action['scale'], 12, 'action scale')
        self.offset = vector(action['offset'], 12, 'action offset')
        if not np.allclose(self.offset, self.default_q[self.action_to_sdk]):
            raise ValueError('Action offset differs from the default joint pose')
        self.min_target = vector(action['min_target'], 12, 'min_target')
        self.max_target = vector(action['max_target'], 12, 'max_target')
        if np.any(self.min_target >= self.max_target):
            raise ValueError('min_target must be less than max_target')
        if (np.any(self.min_target < Q_MIN[self.action_to_sdk])
                or np.any(self.max_target > Q_MAX[self.action_to_sdk])):
            raise ValueError('Action bounds exceed the T2 limits')
        self.max_delta = float(action['max_delta_rad'])
        self.raw_clip = float(action['raw_action_clip'])
        if not (0 < self.max_delta < math.radians(5)):
            raise ValueError('max_delta_rad must be positive and below 5 degrees')
        if not math.isfinite(self.raw_clip) or self.raw_clip <= 0:
            raise ValueError('raw_action_clip must be positive and finite')
        ranges = cfg['commands']['base_velocity']['ranges']
        self.command_ranges = np.array([
            ranges[k] for k in ('lin_vel_x', 'lin_vel_y', 'ang_vel_z')
        ], dtype=np.float32)
        if (self.command_ranges.shape != (3, 2)
                or not np.isfinite(self.command_ranges).all()
                or np.any(self.command_ranges[:, 0] > self.command_ranges[:, 1])):
            raise ValueError('Invalid command ranges')
        terms = cfg['observations']
        if tuple(terms) != tuple(TERM_DIMS):
            raise ValueError(f'Unsupported observation terms/order: {tuple(terms)}')
        self.terms = {}
        for name, size in TERM_DIMS.items():
            term = terms[name]
            params = term.get('params') or {}
            expected = {'command_name': 'base_velocity'} if name == 'velocity_commands' else {}
            if params != expected:
                raise ValueError(f'Unsupported observation params for {name}: {params}')
            history = term['history_length']
            if type(history) is not int or history < 1:
                raise ValueError(f'Invalid history_length for {name}')
            scale = vector(term['scale'], size, f'{name} scale')
            clip = term.get('clip')
            if clip is not None:
                clip = vector(clip, 2, f'{name} clip')
                if clip[0] > clip[1]:
                    raise ValueError(f'Invalid clip for {name}')
            self.terms[name] = (history, scale, clip)
        self.observation_size = sum(
            TERM_DIMS[name] * term[0] for name, term in self.terms.items())


def projected_gravity(quaternion):
    """Rotate world (0,0,-1) into body coordinates; quaternion is w,x,y,z."""
    quat = vector(quaternion, 4, 'quaternion').astype(np.float64)
    norm = np.linalg.norm(quat)
    if norm < 1e-6:
        raise ValueError('Invalid zero quaternion')
    w, x, y, z = quat / norm
    return np.array([2*(w*y-x*z), -2*(y*z+w*x), 2*(x*x+y*y)-1],
                    dtype=np.float32)


@dataclass
class RobotState:
    q: np.ndarray
    dq: np.ndarray
    quaternion: np.ndarray
    gyro: np.ndarray

    def validated(self):
        return RobotState(vector(self.q, 12, 'joint q'), vector(self.dq, 12, 'joint dq'),
                          vector(self.quaternion, 4, 'quaternion'),
                          vector(self.gyro, 3, 'gyroscope'))


class ObservationHistory:
    def __init__(self, config):
        self.config = config
        self.buffers = {}

    def reset(self):
        self.buffers.clear()

    def build(self, state, command, last_action):
        cfg = self.config
        state = state.validated()
        terms = {
            'base_ang_vel': state.gyro,
            'projected_gravity': projected_gravity(state.quaternion),
            'velocity_commands': vector(command, 3, 'command'),
            'joint_pos_rel': (state.q - cfg.default_q)[cfg.observation_to_sdk],
            'joint_vel_rel': state.dq[cfg.observation_to_sdk],
            # The action manager records RAW actor output, before action-term clipping.
            'last_action': vector(last_action, 12, 'last_action'),
        }
        for name, value in terms.items():
            history, scale, clip = cfg.terms[name]
            if clip is not None:
                value = np.clip(value, clip[0], clip[1])
            value = value * scale  # Isaac Lab clips before scaling.
            if name not in self.buffers:
                # Isaac CircularBuffer repeats the first sample after reset.
                self.buffers[name] = np.tile(value, (history, 1))
            else:
                self.buffers[name][:-1] = self.buffers[name][1:]
                self.buffers[name][-1] = value
        return np.concatenate([self.buffers[n].ravel() for n in cfg.terms])[None, :]


class OnnxPolicy:
    def __init__(self, path, observation_size):
        import onnxruntime as ort
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        options.inter_op_num_threads = 1
        options.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
        self.session = ort.InferenceSession(str(path), sess_options=options,
                                           providers=['CPUExecutionProvider'])
        inputs, outputs = self.session.get_inputs(), self.session.get_outputs()
        if (len(inputs) != 1 or inputs[0].type != 'tensor(float)'
                or inputs[0].shape != [1, observation_size]):
            raise ValueError(f'Expected one float32 input [1,{observation_size}]')
        if (len(outputs) != 1 or outputs[0].type != 'tensor(float)'
                or outputs[0].shape != [1, 12]):
            raise ValueError('Expected one float32 output [1,12]')
        self.input_name = inputs[0].name
        self.output_name = outputs[0].name
        self.observation_size = observation_size

    def __call__(self, observation):
        observation = np.asarray(observation, dtype=np.float32)
        if (observation.shape != (1, self.observation_size)
                or not np.isfinite(observation).all()):
            raise ValueError('Invalid policy observation')
        action = self.session.run([self.output_name], {self.input_name: observation})[0]
        return vector(action[0], 12, 'policy output')


class PolicyController:
    """One policy update per step_dt; transport republishes its target separately."""

    def __init__(self, config, policy, stand_duration=0.5, settle_duration=0.25):
        self.config, self.policy = config, policy
        self.stand_duration, self.settle_duration = stand_duration, settle_duration
        if (not all(math.isfinite(x) and x >= 0 for x in
                    (stand_duration, settle_duration))):
            raise ValueError('Startup durations must be nonnegative and finite')
        self.history = ObservationHistory(config)
        self.reset()

    def reset(self):
        self.started_at = None
        self.initial_q = None
        self.target = None
        self.last_action = np.zeros(12, dtype=np.float32)
        self.last_update = None
        self.history.reset()
        self.phase = 'waiting'
        self.inference_count = 0

    def update(self, now, state, command):
        if not math.isfinite(now):
            raise ValueError('Non-finite simulation time')
        state = state.validated()
        projected_gravity(state.quaternion)  # Validate before changing state.
        command = vector(command, 3, 'command')
        if self.last_update is not None and now < self.last_update:
            self.reset()
        cfg = self.config
        if self.started_at is None:
            if np.any(state.q < Q_MIN - 1e-5) or np.any(state.q > Q_MAX + 1e-5):
                raise ValueError('Initial joint state is outside the T2 limits')
            self.started_at = now
            self.initial_q = np.clip(state.q, Q_MIN, Q_MAX).astype(np.float32)
            self.target = self.initial_q.copy()
        if self.last_update is not None and now - self.last_update < cfg.step_dt - 1e-8:
            return self.target.copy()
        self.last_update = now
        elapsed = now - self.started_at
        if elapsed < self.stand_duration + self.settle_duration:
            self.phase = 'standing'
            u = min(1.0, elapsed / self.stand_duration) if self.stand_duration else 1.0
            goal = self.initial_q + (cfg.default_q - self.initial_q) * u*u*(3-2*u)
            self.target += np.clip(goal - self.target, -cfg.max_delta, cfg.max_delta)
            self.last_action.fill(0)
        else:
            self.phase = 'policy'
            command = np.clip(command, cfg.command_ranges[:, 0], cfg.command_ranges[:, 1])
            obs = self.history.build(state, command, self.last_action)
            raw_action = vector(self.policy(obs), 12, 'policy output')
            goal = cfg.offset + cfg.scale * np.clip(raw_action, -cfg.raw_clip, cfg.raw_clip)
            goal = np.clip(goal, cfg.min_target, cfg.max_target)
            sdk_goal = np.empty(12, dtype=np.float32)
            sdk_goal[cfg.action_to_sdk] = goal
            self.target += np.clip(sdk_goal - self.target, -cfg.max_delta, cfg.max_delta)
            self.last_action = raw_action.copy()
            self.inference_count += 1
        self.target = np.clip(self.target, Q_MIN, Q_MAX).astype(np.float32)
        return self.target.copy()
