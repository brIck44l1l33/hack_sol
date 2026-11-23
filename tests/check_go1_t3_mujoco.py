#!/usr/bin/env python3
"""Headless sim-to-sim probe; does not exercise ROS/DDS or the private Judge.

Uses the controller and existing Safety Block's validators on the same schedule
as the launch configuration. Ground truth is used only to score the probe.
"""
import argparse
import json
from pathlib import Path
import sys
import time

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'src/go1_rl_controller'), str(ROOT / 'src/go1_safety')]
from go1_rl_controller.policy import OnnxPolicy, PolicyConfig, PolicyController, RobotState, SDK_JOINTS
from go1_safety.collision_checker import CollisionChecker
from go1_safety.validator import clamp_q, enforce_step_limit
from go1_safety.torque_check import compute_torques, check_torque_limits


def episode(cfg, policy, speed, duration, model_dir, check_torque):
    model = mujoco.MjModel.from_xml_path(str(model_dir / 'scene.xml'))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_KEY, 'home'))
    model.actuator_gainprm[:, 0] = 0
    model.actuator_biasprm[:] = 0
    mujoco.mj_forward(model, data)
    qadr, dadr = [], []
    for name in SDK_JOINTS:
        joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        qadr.append(int(model.jnt_qposadr[joint]))
        dadr.append(int(model.jnt_dofadr[joint]))
    checker = CollisionChecker(str(model_dir / 'scene.xml'),
                               str(model_dir / 't2_collision_pairs.csv'))
    controller = PolicyController(cfg, policy)
    safe_q = data.qpos[qadr].copy()
    safe_kp, safe_kd = np.full(12, 30.0), np.full(12, 0.5)
    counts = {'accepted': 0, 'collision_rejected': 0, 'torque_rejected': 0}
    tau_limit = np.array([23.7, 23.7, 35.55]*4)
    next_publish = 0.0
    bad_since = None
    max_progress = 0.0
    min_height = float(data.qpos[2])
    start_x = float(data.qpos[0])
    outcome = 'timeout'
    start = time.perf_counter()
    while data.time < 1.5 + duration:
        if data.time >= next_publish - 1e-9:
            next_publish += 0.01
            state = RobotState(data.qpos[qadr].copy(), data.qvel[dadr].copy(),
                               data.qpos[3:7].copy(), data.qvel[3:6].copy())
            # Judge command after its 1.5 s warmup.
            cmd = [speed if data.time >= 1.5 else 0.0, 0.0, 0.0]
            target = controller.update(float(data.time), state, cmd)
            candidate = enforce_step_limit(clamp_q(target), safe_q)
            if not checker.check_transition(safe_q, candidate):
                counts['collision_rejected'] += 1
            elif check_torque and not check_torque_limits(compute_torques(
                    candidate, np.zeros(12), cfg.kp, cfg.kd, np.zeros(12), state.q, state.dq)):
                counts['torque_rejected'] += 1
            else:
                safe_q = np.asarray(candidate)
                safe_kp, safe_kd = cfg.kp, cfg.kd
                counts['accepted'] += 1
        tau = np.clip(safe_kp * (safe_q-data.qpos[qadr]) - safe_kd*data.qvel[dadr],
                      -tau_limit, tau_limit)
        data.qfrc_applied[:] = 0
        data.qfrc_applied[dadr] = tau
        mujoco.mj_step(model, data)
        if not np.isfinite(data.qpos).all():
            outcome = 'nonfinite'
            break
        min_height = min(min_height, float(data.qpos[2]))
        if data.time >= 1.5:
            w, x, y, z = data.qpos[3:7]
            roll = np.arctan2(2*(w*x+y*z), 1-2*(x*x+y*y))
            pitch = np.arcsin(np.clip(2*(w*y-z*x), -1, 1))
            bad = data.qpos[2] < 0.16 or abs(roll) > np.deg2rad(50) or abs(pitch) > np.deg2rad(50)
            if bad:
                if bad_since is None:
                    bad_since = float(data.time)
                if data.time - bad_since > 0.5:
                    outcome = 'fall'
                    break
            else:
                bad_since = None
            progress = float(data.qpos[0]) - start_x
            max_progress = max(max_progress, progress)
            if progress >= 3.0:
                outcome = 'success'
                break
    return {
        'outcome': outcome, 'sim_time_s': round(float(data.time), 3),
        'forward_m': round(float(data.qpos[0])-start_x, 4),
        'max_forward_m': round(max_progress, 4),
        'min_height_m': round(min_height, 4),
        'policy_steps': controller.inference_count, **counts,
        'wall_time_s': round(time.perf_counter()-start, 3),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--episodes', type=int, default=1)
    parser.add_argument('--speed', type=float, default=0.3)
    parser.add_argument('--duration', type=float, default=90.0)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--disable-torque-check', action='store_true',
                        help='Diagnostic comparison only; default mirrors Safety Block')
    args = parser.parse_args()
    if args.episodes < 1 or not 0.1 <= args.speed <= 0.6 or not 0 < args.duration <= 90:
        parser.error('episodes >= 1, speed 0.1..0.6, duration (0,90] required')
    package = ROOT / 'src/go1_rl_controller'
    cfg = PolicyConfig(package / 'config/deploy.yaml')
    policy = OnnxPolicy(package / 'models/policy.onnx', cfg.observation_size)
    results = []
    for i in range(args.episodes):
        result = episode(cfg, policy, args.speed, args.duration,
                         ROOT / 'src/go1_safety/models', not args.disable_torque_check)
        results.append(result)
        print(json.dumps({'episode': i+1, **result}), flush=True)
    report = {
        'transport': 'direct Python; ROS/DDS and private Judge not exercised',
        'mujoco_version': mujoco.__version__,
        'speed_mps': args.speed, 'torque_check': not args.disable_torque_check,
        'deterministic_identical_initial_state': True,
        'successful_episodes': sum(r['outcome'] == 'success' for r in results),
        'episodes': results,
    }
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')


if __name__ == '__main__':
    main()
