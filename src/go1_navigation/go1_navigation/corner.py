"""Local SE(2) corner feasibility from the sensed map; no simulator data."""
import math
import numpy as np
from .geometry import wrap
from .policy import swept_translation_clear


def rotation_clear(grid,pose,target_yaw,half_length=.395,half_width=.265):
    """Check the entire shortest rotation, including occupied cell area."""
    if not all(math.isfinite(v) for v in (*pose,target_yaw)):return False
    if grid.res<=0:return False
    step=min(grid.res/2.,.025)
    padding=grid.res/math.sqrt(2.)
    xs=np.linspace(-half_length-padding,half_length+padding,
                   max(2,math.ceil(2*(half_length+padding)/step)+1))
    ys=np.linspace(-half_width-padding,half_width+padding,
                   max(2,math.ceil(2*(half_width+padding)/step)+1))
    u,v=np.meshgrid(xs,ys);u=u.ravel();v=v.ravel()
    delta=wrap(target_yaw-pose[2])
    angle_step=min(.05,step/max(math.hypot(half_length,half_width),.01))
    for f in np.linspace(0.,1.,max(2,math.ceil(abs(delta)/angle_step)+1)):
        angle=pose[2]+f*delta;c,s=math.cos(angle),math.sin(angle)
        x=pose[0]+c*u-s*v-grid.origin[0];y=pose[1]+s*u+c*v-grid.origin[1]
        cols=np.floor((grid.c*x+grid.s*y)/grid.res).astype(int)
        rows=np.floor((-grid.s*x+grid.c*y)/grid.res).astype(int)
        if np.any(rows<0) or np.any(cols<0) or np.any(rows>=grid.grid.shape[0]) or np.any(cols>=grid.grid.shape[1]):return False
        cells=grid.grid[rows,cols]
        if np.any(cells<0) or np.any(cells>=25):return False
    return True


def path_corner(points,pose,lookahead=.4,threshold=.7,headings=None,prefer_forward=False):
    """Local tangent; forward mode never substitutes the opposite heading."""
    if len(points)<3:return None
    p=np.asarray(points,dtype=float)
    if p.ndim!=2 or p.shape[1]!=2 or not np.isfinite(p).all():return None
    start=int(np.argmin(np.sum((p-np.asarray(pose[:2]))**2,axis=1)))
    p=p[start:]
    if len(p)<3:return None
    lengths=np.linalg.norm(np.diff(p,axis=0),axis=1)
    arc=np.r_[0.,np.cumsum(lengths)]
    if arc[-1]<.15:return None
    if headings is not None and not prefer_forward:
        angles=np.asarray(headings,dtype=float)[start:]
        if len(angles)==len(p) and np.isfinite(angles).all():
            # Lattice may put several rotation poses at exactly the same XY.
            # Their yaw, rather than a zero-length tangent, carries the turn.
            indices=np.flatnonzero(arc<=lookahead+1e-9)
            if len(indices):
                index=max(indices,key=lambda i:abs(wrap(angles[i]-pose[2])))
                angle=wrap(angles[index]-pose[2])
                if threshold<=abs(angle)<=math.pi/2+.2:
                    return {'heading':float(angles[index]),'anchor':p[index].tolist(),'angle':angle}
    at=min(lookahead,float(arc[-1]))
    before=max(0,int(np.searchsorted(arc,max(0.,at-.1),side='right'))-1)
    after=min(len(p)-1,int(np.searchsorted(arc,min(arc[-1],at+.1))))
    vector=p[after]-p[before]
    if np.linalg.norm(vector)<.05:return None
    heading=math.atan2(vector[1],vector[0])
    # A quadruped may track a segment in reverse without turning 180 degrees.
    if not prefer_forward and abs(wrap(heading+math.pi-pose[2]))<abs(wrap(heading-pose[2])):
        heading=wrap(heading+math.pi)
    angle=wrap(heading-pose[2])
    if abs(angle)<threshold:return None
    index=min(len(p)-1,int(np.searchsorted(arc,at)))
    return {'heading':heading,'anchor':p[index].tolist(),'angle':angle}


def corner_plan(grid,pose,request,max_shift=.4,step=.1,
                half_length=.395,half_width=.265):
    """Find a nearby staging pose: translate at current yaw, then rotate.

    This refines a local corner in x/y/yaw; it is not a replacement for the
    global planner. Candidates require both complete sweeps in known free map.
    """
    heading=request['heading'];anchor=request['anchor']
    if abs(wrap(heading-pose[2]))<.15:return None
    c,s=math.cos(pose[2]),math.sin(pose[2]);candidates=[]
    n=int(math.ceil(max_shift/step))
    for i in range(-n,n+1):
        for j in range(-n,n+1):
            dx,dy=i*step,j*step;distance=math.hypot(dx,dy)
            if distance>max_shift+1e-9:continue
            xy=(pose[0]+c*dx-s*dy,pose[1]+s*dx+c*dy)
            anchor_distance=math.dist(xy,anchor)
            # Avoid rotating far before the bend and immediately turning back.
            if anchor_distance>.2:continue
            candidates.append((2*anchor_distance+.5*distance,dx,dy,xy))
    for score,dx,dy,xy in sorted(candidates):
        if not swept_translation_clear(grid,pose,dx,dy,half_length,half_width,margin=0.):continue
        stage=(xy[0],xy[1],pose[2])
        if not rotation_clear(grid,stage,heading,half_length,half_width):continue
        return {'xy':xy,'dx':dx,'dy':dy,'heading':heading,
                'shift_m':math.hypot(dx,dy),'angle':wrap(heading-pose[2]),'score':score}
    return None
