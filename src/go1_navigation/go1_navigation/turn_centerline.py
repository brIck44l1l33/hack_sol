"""Path-only medial-clearance correction near bends. No ROS or simulator data."""
import math
import time
import numpy as np
from scipy.ndimage import map_coordinates
from .geometry import wrap
from .rrt_local import densify


def bend_mask(points,window=.35):
    """Recognise a turn over arc length, rather than staircase grid edges."""
    xy=np.asarray(points)[:,:2]
    arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(xy,axis=0),axis=1))]
    bends=[]
    for i in range(1,len(xy)-1):
        left=max(0,int(np.searchsorted(arc,arc[i]-window)))
        right=min(len(xy)-1,int(np.searchsorted(arc,arc[i]+window)))
        a=xy[i]-xy[left];b=xy[right]-xy[i]
        if min(np.linalg.norm(a),np.linalg.norm(b))<.10:continue
        turn=abs(wrap(math.atan2(b[1],b[0])-math.atan2(a[1],a[0])))
        if .35<=turn<=2.7:bends.append(i)
    active=np.zeros(len(xy),dtype=bool)
    for i in bends:active|=np.abs(arc-arc[i])<=.55
    # Preserve the initial/final approach, exact endpoints and endpoint yaws.
    active&=(arc>.15)&(arc[-1]-arc>.15)
    return active


def sample_field(grid,field,xy):
    d=np.asarray(xy)-np.asarray(grid.origin)
    col=(grid.c*d[:,0]+grid.s*d[:,1])/grid.res-.5
    row=(-grid.s*d[:,0]+grid.c*d[:,1])/grid.res-.5
    return map_coordinates(field,[row,col],order=1,mode='constant',cval=0.)


def tangents(xy,original,active):
    out=[tuple(p) for p in original]
    for i in np.flatnonzero(active):
        d=xy[i+1]-xy[i-1]
        if np.linalg.norm(d)<1e-7:continue
        angle=math.atan2(d[1],d[0])
        # Retain the forward/reverse orientation chosen by the original route.
        if abs(wrap(angle+math.pi-original[i][2]))<abs(wrap(angle-original[i][2])):
            angle=wrap(angle+math.pi)
        out[i]=(float(xy[i,0]),float(xy[i,1]),angle)
    return out


def center_turns(poses,grid,collision,budget=.5,cancel=lambda:False):
    """Only bend geometry changes; every returned replacement has full sweep proof.

    Unknown cells count as obstacles. Offset from the supplied path is bounded
    to 30cm. On uncertainty retain a valid input, otherwise refuse a replacement.
    """
    source=[tuple(map(float,p)) for p in poses]
    if len(source)<3:return source,{'state':'unchanged','reason':'short_path'}
    if len(source)>5000 or not np.isfinite(np.asarray(source)).all():
        return None,{'state':'rejected','reason':'invalid_path'}
    deadline=time.monotonic()+max(.01,min(float(budget),1.))
    # Zero-length rotation poses represent a deliberate spin, not a corner cut.
    if any(math.dist(a[:2],b[:2])<1e-6 and abs(wrap(b[2]-a[2]))>.1 for a,b in zip(source,source[1:])):
        return source,{'state':'unchanged','reason':'explicit_rotation'}
    dense=densify(source,step=.04,angle_step=.08)
    if len(dense)>6000:return source,{'state':'unchanged','reason':'path_too_large'}
    active=bend_mask(dense)
    if not active.any():return source,{'state':'unchanged','reason':'no_bend'}
    original=np.asarray(dense);xy=original[:,:2].copy();best=xy.copy()
    # Work on the observed map, independently of inflation costs/colour.
    field=grid.clearance
    gy,gx=np.gradient(field,grid.res)
    base=sample_field(grid,field,xy)[active]
    base_mean=float(np.minimum(base,.8).mean())
    base_min=float(base.min());best_score=base_mean
    iterations=0
    for iteration in range(60):
        if cancel():return None,{'state':'canceled'}
        if time.monotonic()>=deadline:break
        dx=sample_field(grid,gx,xy);dy=sample_field(grid,gy,xy)
        gradient=np.column_stack((grid.c*dx-grid.s*dy,grid.s*dx+grid.c*dy))
        norm=np.linalg.norm(gradient,axis=1)
        gradient/=np.maximum(1.,norm)[:,None]
        # No incentive to wander into a room to gain unbounded clearance.
        gradient[sample_field(grid,field,xy)>=.8]=0.
        tension=np.zeros_like(xy);tension[1:-1]=(xy[:-2]+xy[2:])/2-xy[1:-1]
        delta=.012*gradient+.25*tension-.015*(xy-original[:,:2])
        candidate=xy.copy();candidate[active]+=delta[active]
        offset=candidate-original[:,:2];length=np.linalg.norm(offset,axis=1)
        candidate=original[:,:2]+offset*np.minimum(1.,.30/np.maximum(length,1e-9))[:,None]
        values=sample_field(grid,field,candidate)
        # Never optimise through unknown/occupied cells to the opposite side.
        valid=values>grid.res*.5
        xy[active&valid]=candidate[active&valid]
        values=sample_field(grid,field,xy)[active]
        score=float(np.minimum(values,.8).mean())-.15*float(np.mean(np.sum((xy[active]-original[active,:2])**2,axis=1)))
        if values.min()>=base_min-grid.res*.25 and score>best_score:
            best=xy.copy();best_score=score
        iterations=iteration+1
    if cancel():return None,{'state':'canceled'}
    # Check interpolation between samples and every corner of the existing body.
    for fraction in (1.,.75,.5,.25):
        moved=original[:,:2]+fraction*(best-original[:,:2])
        shift=float(np.max(np.linalg.norm(moved-original[:,:2],axis=1)))
        if shift<grid.res*.25:continue
        proposal=tangents(moved,dense,active)
        if collision.path_clear(proposal):
            return proposal,{'state':'centered','max_shift_m':shift,'iterations':iterations,
                             'clearance_before_m':base_mean,
                             'clearance_after_m':float(np.minimum(sample_field(grid,field,moved)[active],.8).mean())}
    return source,{'state':'unchanged','reason':'no_proven_centered_improvement','iterations':iterations}


def refine_path_message(path,map_message,half,budget=.5,cancel=lambda:False):
    """ROS-message adapter kept importable without ROS for offline regressions."""
    import copy
    from .frontiers import FrontierMap
    from .footprint_collision import FootprintCollision
    from .geometry import yaw
    if path.header.frame_id!='map' or len(path.poses)<3 or map_message is None:
        return path,{'state':'unchanged','reason':'map_or_path_unavailable'}
    if getattr(getattr(map_message,'header',None),'frame_id','map') not in ('','map'):
        return path,{'state':'unchanged','reason':'map_frame_mismatch'}
    grid=FrontierMap(map_message,0.)
    poses=[(p.pose.position.x,p.pose.position.y,yaw(p.pose.orientation)) for p in path.poses]
    refined,status=center_turns(poses,grid,FootprintCollision(grid,*half),budget,cancel)
    if refined is None:return None,status
    if status['state']!='centered':return path,status
    result=copy.deepcopy(path);result.poses=[]
    for x,y,angle in refined:
        p=copy.deepcopy(path.poses[0]);p.header=copy.deepcopy(path.header)
        p.pose.position.x=x;p.pose.position.y=y
        p.pose.orientation.x=0.;p.pose.orientation.y=0.
        p.pose.orientation.z=math.sin(angle/2);p.pose.orientation.w=math.cos(angle/2)
        result.poses.append(p)
    result.poses[0]=copy.deepcopy(path.poses[0]);result.poses[-1]=copy.deepcopy(path.poses[-1])
    return result,status
