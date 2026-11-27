"""Early exploration handover requires measured travel and known line of sight."""
import math
from .frontier_ranking import free_line


def near_waypoint_ready(grid,pose,target_xy,moved,radius,min_progress):
    if grid is None or pose is None:return False
    if not all(math.isfinite(v) for v in (*pose,*target_xy,moved,radius,min_progress)):return False
    if not 0<radius<=1. or min_progress<=0 or moved+1e-9<min_progress:return False
    if math.dist(pose[:2],target_xy)>radius+1e-9:return False
    return free_line(grid,pose[:2],target_xy)
