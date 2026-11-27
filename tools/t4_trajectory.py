"""ROS-free motion definitions and diagnostic acceleration summaries."""
import math
import numpy as np


def motion_phases(trajectory, side=1.):
    if trajectory == 'square':
        if not math.isfinite(side) or not .5 <= side <= 3:
            raise ValueError('side must be 0.5..3 m')
        return [phase for i in range(4) for phase in
                [(f'straight_{i}', side / .2, .2, 0.),
                 (f'turn_{i}', math.pi / 2 / .3, 0., .3)]]
    raise ValueError('Unknown trajectory')


def acceleration_summary(inputs, phases):
    result = {'scope': 'diagnostic only; not a T4 score or proof of stationary motion', 'channels': {}}
    for key in ('acceleration', 'acceleration_filtered'):
        rows = inputs.get(key, [])
        per_phase = {}
        for name, start, end in phases:
            values = np.asarray([r[1:4] for r in rows if start <= r[0] <= end], dtype=float)
            if not len(values):
                per_phase[name] = {'samples': 0}
                continue
            norms = np.linalg.norm(values, axis=1)
            per_phase[name] = {'samples': len(values),
                               'mean_mps2': values.mean(axis=0).tolist(),
                               'std_mps2': values.std(axis=0).tolist(),
                               'mean_vector_norm_mps2': float(np.linalg.norm(values.mean(axis=0))),
                               'rms_norm_mps2': float(np.sqrt(np.mean(norms ** 2))),
                               'p95_norm_mps2': float(np.percentile(norms, 95)),
                               'max_norm_mps2': float(norms.max())}
        result['channels'][key] = per_phase
    return result
