"""T5 scan self-mask in the XY projection of the trunk, independent of ROS."""
import math
import numpy as np
from .geometry import transform_points


def filter_ranges(ranges, angle_min, angle_increment, range_min, range_max,
                  sensor_to_trunk, body_length, body_width, padding):
    """Replace only valid returns in the body projection with NaN.

    No clearing rays are invented: NaN means no usable measurement, not free
    space. Beam indices, invalid readings and outside-body ranges are retained.
    The caller supplies the sensor-to-trunk TF at the original scan timestamp.
    This is a 2D body-projection mask, not a claim of 3D surface intersection.
    """
    values = (angle_min, angle_increment, range_min, range_max,
              body_length, body_width, padding)
    if not all(math.isfinite(v) for v in values):
        raise ValueError('non-finite scan geometry or mask dimensions')
    if (range_min < 0 or range_max <= range_min or body_length <= 0
            or body_width <= 0 or padding < 0):
        raise ValueError('invalid scan range or body dimensions')
    output = np.asarray(ranges, dtype=np.float32).copy()
    if output.ndim != 1 or (len(output) > 1 and angle_increment == 0):
        raise ValueError('invalid scan shape or angular increment')
    valid = np.isfinite(output) & (output >= range_min) & (output <= range_max)
    indices = np.flatnonzero(valid)
    angles = angle_min + indices * angle_increment
    points = np.column_stack((output[indices] * np.cos(angles),
                              output[indices] * np.sin(angles),
                              np.zeros(len(indices))))
    body = transform_points(points, sensor_to_trunk)
    if not np.isfinite(body).all():
        raise ValueError('invalid sensor-to-trunk transform')
    inside = ((np.abs(body[:, 0]) <= body_length / 2 + padding)
              & (np.abs(body[:, 1]) <= body_width / 2 + padding))
    removed = indices[inside]
    output[removed] = np.nan
    examples = body[inside][:5].round(4).tolist()
    return output, len(removed), examples
