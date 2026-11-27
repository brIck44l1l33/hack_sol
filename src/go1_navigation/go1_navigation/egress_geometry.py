"""Bounded translation out of a shallow existing envelope overlap; no rotation."""
import math
import numpy as np
from .geometry import wrap


def rectangle_distance(points,pose,half):
    points=np.asarray(points,dtype=float).reshape(-1,2)
    c,s=math.cos(pose[2]),math.sin(pose[2]);d=points-np.asarray(pose[:2])
    local=np.c_[c*d[:,0]+s*d[:,1],-s*d[:,0]+c*d[:,1]]
    q=np.abs(local)-np.asarray(half)
    return np.linalg.norm(np.maximum(q,0.),axis=1)+np.minimum(np.max(q,axis=1),0.)


def prove_points(points,origin,current,delta,half,overlap=.02,radius=0.,authorized=None,require_overlap=True,lateral_release=False):
    p=np.asarray(points,dtype=float)
    if p.ndim!=2 or p.shape[1]!=2 or not np.isfinite(p).all():return False,'invalid_points',np.zeros((0,2))
    if not all(math.isfinite(v) for v in (*origin,*current,*delta,*half,overlap,radius)):return False,'invalid_geometry',np.zeros((0,2))
    total=math.hypot(*delta)
    bound=min(.08,.2*half[1]) if lateral_release else .02
    if not .025<=total<=.100001 or min(half)<=0 or not 0<=overlap<=bound:return False,'invalid_bounds',np.zeros((0,2))
    if lateral_release and abs(delta[0])>1e-9:return False,'release_must_be_lateral',np.zeros((0,2))
    if abs(delta[0])>1e-9 and abs(delta[1])>1e-9 or delta[0]>1e-9:return False,'invalid_direction',np.zeros((0,2))
    c,s=math.cos(origin[2]),math.sin(origin[2]);world=np.array([c*delta[0]-s*delta[1],s*delta[0]+c*delta[1]])
    unit=world/total;offset=np.asarray(current[:2])-origin[:2]
    progress=float(offset@unit);cross=abs(offset[0]*unit[1]-offset[1]*unit[0])
    if progress<-.005 or progress>total+.01 or cross>.01 or abs(wrap(current[2]-origin[2]))>.03:
        return False,'motion_out_of_bounds',np.zeros((0,2))
    initial=rectangle_distance(p,origin,half)-radius;inside=initial<-1e-8;hits=p[inside]
    if require_overlap and not np.any(inside):return False,'no_initial_overlap',hits
    if np.any(initial < -(overlap+radius)-1e-8):return False,'overlap_too_deep',hits
    if authorized is not None and len(hits):
        a=np.asarray(authorized,dtype=float).reshape(-1,2)
        if not len(a) or np.any(np.min(np.sum((hits[:,None,:]-a[None,:,:])**2,axis=2),axis=1)>(.03+radius)**2):
            return False,'new_overlap',hits
    end=np.asarray(current[:2])+unit*max(0.,total-progress)
    poses=[current]
    for f in np.linspace(0.,1.,max(2,math.ceil(math.dist(current[:2],end)/.005)+1)):
        poses.append((current[0]+f*(end[0]-current[0]),current[1]+f*(end[1]-current[1]),current[2]))
    nominal=rectangle_distance(p,(end[0],end[1],current[2]),half)-radius
    if not lateral_release and np.any(nominal[inside]<.005):return False,'does_not_clear_overlap',hits
    # Extra known-free stopping room beyond the commanded endpoint.
    for extra in (.005,.010,.015):
        stop=end+unit*extra;poses.append((stop[0],stop[1],current[2]))
    # Fixed total uncertainty budget relative to the lease origin, never per tick.
    # Micrometre monotonicity is not meaningful with walking odometry and fresh scans.
    uncertainty=.002
    for pose in poses:
        d=rectangle_distance(p,pose,half)-radius
        if np.any(d[inside]<-(overlap+radius)-1e-8):return False,'overlap_too_deep',hits
        if np.any(d[~inside]<-1e-8):return False,'new_swept_collision',hits
        if np.any(d[inside]<initial[inside]-uncertainty):return False,'overlap_worsens',hits
    if not lateral_release and np.any(d[inside]<.005):return False,'does_not_clear_overlap',hits
    return True,'clear_egress',hits


def map_points(grid,origin,delta,half,map_from_odom):
    """Conservative cell disks in the local swept region, including unknown."""
    tx,ty,angle=map_from_odom;c,s=math.cos(angle),math.sin(angle)
    heading=origin[2];u,v=math.cos(heading),math.sin(heading)
    end=(origin[0]+u*delta[0]-v*delta[1],origin[1]+v*delta[0]+u*delta[1])
    radius=math.hypot(*half)+grid.res+.04
    centres=np.array([origin[:2],end]);mapped=centres@np.array([[c,s],[-s,c]])+np.array([tx,ty])
    corners=[grid.cell((x+sx*radius,y+sy*radius)) for x,y in mapped for sx in (-1,1) for sy in (-1,1)]
    height,width=grid.grid.shape
    # Clip the ROI, but explicitly add out-of-map cells as unknown; no free edge.
    r0=min(p[0] for p in corners);r1=max(p[0] for p in corners)
    c0=min(p[1] for p in corners);c1=max(p[1] for p in corners)
    if (r1-r0+1)*(c1-c0+1)>50000:raise ValueError('map_roi_too_large')
    rr,cc=np.meshgrid(np.arange(r0,r1+1),np.arange(c0,c1+1),indexing='ij')
    valid=(rr>=0)&(cc>=0)&(rr<height)&(cc<width)
    blocked=np.ones(rr.shape,dtype=bool);values=grid.grid[rr[valid],cc[valid]]
    blocked[valid]=(values<0)|(values>=25)
    rows,cols=rr[blocked],cc[blocked]
    mx=(cols+.5)*grid.res;my=(rows+.5)*grid.res
    wx=grid.origin[0]+grid.c*mx-grid.s*my;wy=grid.origin[1]+grid.s*mx+grid.c*my
    x=wx-tx;y=wy-ty
    return np.c_[c*x+s*y,-s*x+c*y],grid.res/math.sqrt(2.)


def prove_egress(points,grid,origin,current,delta,half,map_from_odom,authorized=None,require_overlap=True,lateral_release=False):
    options=({'lateral_release':True,'overlap':min(.08,.2*half[1])} if lateral_release else {})
    allowed=None if authorized is None else authorized.get('sensors')
    ok,reason,hits=prove_points(points,origin,current,delta,half,authorized=allowed,require_overlap=require_overlap,**options)
    if not ok:return False,reason,None
    cells,radius=map_points(grid,origin,delta,half,map_from_odom)
    allowed=None if authorized is None else authorized.get('map')
    ok,reason,map_hits=prove_points(cells,origin,current,delta,half,radius=radius,authorized=allowed,require_overlap=False,**options)
    if not ok:return False,'map_'+reason,None
    return True,'clear_egress',{'sensors':hits,'map':map_hits}
