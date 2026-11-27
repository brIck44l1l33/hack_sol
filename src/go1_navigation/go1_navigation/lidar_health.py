"""Shared validation for the sole obstacle sensor in the T5 launch."""
import math
import numpy as np


def scan_problem(scan):
    values=(scan.angle_min,scan.angle_increment,scan.range_min,scan.range_max)
    if (not all(math.isfinite(v) for v in values) or scan.angle_increment<=0
            or scan.range_min<0 or scan.range_max<=scan.range_min):
        return 'invalid_scan_geometry'
    ranges=np.asarray(scan.ranges,dtype=float)
    if ranges.ndim!=1 or len(ranges)<20:return 'scan_coverage_unproven'
    span=scan.angle_increment*len(ranges)
    if not 2*math.pi-2*scan.angle_increment<=span<=2*math.pi+2*scan.angle_increment:
        return 'scan_not_full_circle'
    valid=np.isfinite(ranges)&(ranges>=scan.range_min)&(ranges<=scan.range_max)
    known=valid|np.isposinf(ranges)
    if np.mean(known)<.5:return 'scan_coverage_unproven'
    return None
