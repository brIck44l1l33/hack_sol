"""Live free-space proof for a short fixed-heading recovery, independent of costs."""
from dataclasses import dataclass
import math
import numpy as np
from .geometry import wrap


@dataclass
class LaserView:
    stamp: float
    xy: tuple
    yaw: float
    angle_min: float
    angle_increment: float
    range_min: float
    range_max: float
    ranges: np.ndarray


def forward_path_distance(points, pose, maximum=.2):
    """Use only the near, straight, forward part of an actual planned path."""
    p=np.asarray(points,dtype=float)
    if p.ndim!=2 or p.shape[1]!=2 or len(p)<2 or not np.isfinite(p).all():return None
    nearest=int(np.argmin(np.sum((p-np.asarray(pose[:2]))**2,axis=1)))
    if math.dist(p[nearest],pose[:2])>.20:return None
    c,s=math.cos(pose[2]),math.sin(pose[2]);last=0.
    for point in p[nearest:]:
        x,y=point-np.asarray(pose[:2]);forward=c*x+s*y;side=-s*x+c*y
        if forward<-.04:continue
        if abs(side)>.06 or (forward>.05 and abs(math.atan2(side,forward))>.35):break
        if forward<last-.03:break
        last=max(last,float(forward))
        if last>=maximum:return maximum
    return min(maximum,last) if last>=.10 else None


def forward_clearance(pose, distance, scan, depth, half_length, half_width, margin=.02):
    """Reject hits in the ENTIRE swept box and require lidar free-ray coverage.

    +inf is an explicit no-return up to range_max. NaN, -inf, out-of-range
    readings and uncovered sectors are unknown, never evidence of free space.
    Coordinates of scan origin, depth points and pose all use fixed odom.
    """
    if scan is None or not all(math.isfinite(v) for v in (*pose,distance,half_length,half_width,margin)):
        return False,'invalid_geometry'
    if not 0<distance<=.25 or min(half_length,half_width)<=0 or margin<0:
        return False,'invalid_geometry'
    values=(scan.angle_min,scan.angle_increment,scan.range_min,scan.range_max,scan.yaw,*scan.xy)
    if not all(math.isfinite(v) for v in values) or scan.angle_increment<=0 or scan.range_min<0 or scan.range_max<=scan.range_min:
        return False,'invalid_scan'
    ranges=np.asarray(scan.ranges,dtype=float)
    if ranges.ndim!=1 or len(ranges)<3:return False,'invalid_scan'
    depth=np.asarray(depth,dtype=float)
    if depth.ndim!=2 or depth.shape[1]!=3 or not np.isfinite(depth).all():return False,'invalid_depth'
    valid=np.isfinite(ranges)&(ranges>=scan.range_min)&(ranges<=scan.range_max)
    angle=scan.yaw+scan.angle_min+scan.angle_increment*np.arange(len(ranges))
    hits=np.c_[scan.xy[0]+ranges[valid]*np.cos(angle[valid]),
               scan.xy[1]+ranges[valid]*np.sin(angle[valid])]
    points=np.concatenate((hits,depth[:,:2]),axis=0)
    c,s=math.cos(pose[2]),math.sin(pose[2])
    dx=points[:,0]-pose[0];dy=points[:,1]-pose[1]
    x=c*dx+s*dy;y=-s*dx+c*dy
    inside=(x>=-half_length-margin)&(x<=half_length+distance+margin)&(np.abs(y)<=half_width+margin)
    if np.any(inside):return False,'obstacle_in_swept_body'
    # Every measured beam intersecting the new strip must be known and clear.
    # This also catches a narrow invalid sector between the grid probes below.
    ox=c*(scan.xy[0]-pose[0])+s*(scan.xy[1]-pose[1])
    oy=-s*(scan.xy[0]-pose[0])+c*(scan.xy[1]-pose[1])
    directions=(np.cos(angle-pose[2]),np.sin(angle-pose[2]))
    enter=np.zeros(len(ranges));leave=np.full(len(ranges),np.inf)
    for origin,direction,low,high in ((ox,directions[0],half_length+margin,half_length+distance+margin),
                                      (oy,directions[1],-half_width-margin,half_width+margin)):
        moving=np.abs(direction)>1e-10
        t0=np.divide(low-origin,direction,out=np.full(len(ranges),-np.inf),where=moving)
        t1=np.divide(high-origin,direction,out=np.full(len(ranges),np.inf),where=moving)
        axis_low=np.minimum(t0,t1);axis_high=np.maximum(t0,t1)
        if not low<=origin<=high:axis_high[~moving]=-np.inf
        enter=np.maximum(enter,axis_low);leave=np.minimum(leave,axis_high)
    intersects=(leave>=enter)&(leave>0)
    known=np.isposinf(ranges)|valid
    free_range=np.where(np.isposinf(ranges),scan.range_max,ranges)
    if not np.any(intersects) or np.any(~known[intersects]) or np.any(free_range[intersects]<leave[intersects]+.02):
        return False,'scan_free_space_unproven'
    # Prove coverage of the newly swept front strip, not just an empty cloud.
    xs=np.linspace(half_length+margin,half_length+distance+margin,
                   max(2,math.ceil(distance/.025)+1))
    ys=np.linspace(-half_width-margin,half_width+margin,
                   max(2,math.ceil(2*(half_width+margin)/.025)+1))
    u,v=np.meshgrid(xs,ys)
    wx=pose[0]+c*u-s*v-scan.xy[0];wy=pose[1]+s*u+c*v-scan.xy[1]
    bearings=(np.arctan2(wy,wx)-scan.yaw-scan.angle_min)%(2*math.pi)
    indices=np.rint(bearings/scan.angle_increment).astype(int)
    full=scan.angle_increment*len(ranges)>=2*math.pi-2*scan.angle_increment
    required=np.hypot(wx,wy)+.02
    for offset in (-1,0,1):
        idx=indices+offset
        if full:idx%=len(ranges)
        elif np.any(idx<0) or np.any(idx>=len(ranges)):return False,'scan_sector_unobserved'
        measured=ranges[idx]
        known=(np.isposinf(measured)|
               (np.isfinite(measured)&(measured>=scan.range_min)&(measured<=scan.range_max)))
        free_range=np.where(np.isposinf(measured),scan.range_max,measured)
        if np.any(~known) or np.any(free_range<required):return False,'scan_free_space_unproven'
    return True,'clear'
