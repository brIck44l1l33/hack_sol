"""T5 motion policy: directional camera freshness and bounded recovery clearance."""
import math
import numpy as np

CAMERAS=('/camera','/camera_chin','/camera_left','/camera_right','/camera_rearDown')


def required_cameras(vx,vy,wz,threshold=.005):
    required=set()
    if vx>threshold:required.update(('/camera','/camera_chin'))
    if vx < -threshold:required.add('/camera_rearDown')
    if vy>threshold:required.add('/camera_left')
    if vy < -threshold:required.add('/camera_right')
    if abs(wz)>threshold:required.update(CAMERAS)
    return sorted(required)


def camera_problems(now,stamps,required,max_age=.4,future=.05):
    problems=[]
    for name in required:
        stamp=stamps.get(name)
        if not isinstance(stamp,(int,float)) or not math.isfinite(stamp) or stamp<0:
            problems.append(name+':missing')
        elif now-stamp < -future-1e-9:problems.append(name+':future')
        elif now-stamp>max_age+1e-9:problems.append(name+':stale')
    return problems


def swept_translation_clear(grid,pose,dx,dy,half_length=.41,half_width=.28,margin=.03):
    """Conservative map-cell sampling for a fixed-heading recovery translation.

    Expanded by half a cell diagonal to account for occupied cell area; unknown
    and out-of-map cells reject the manoeuvre. Not a replacement for live checking.
    """
    if not all(math.isfinite(v) for v in (*pose,dx,dy)):return False
    if not hasattr(grid,'res') or grid.res<=0:return False
    step=min(grid.res/2.,.025)
    padding=margin+grid.res/math.sqrt(2.)
    xs=np.linspace(-half_length-padding,half_length+padding,
                   max(2,math.ceil(2*(half_length+padding)/step)+1))
    ys=np.linspace(-half_width-padding,half_width+padding,
                   max(2,math.ceil(2*(half_width+padding)/step)+1))
    u,v=np.meshgrid(xs,ys);u=u.ravel();v=v.ravel()
    c,s=math.cos(pose[2]),math.sin(pose[2])
    for f in np.linspace(0.,1.,max(2,math.ceil(math.hypot(dx,dy)/step)+1)):
        x=pose[0]+c*(u+f*dx)-s*(v+f*dy)
        y=pose[1]+s*(u+f*dx)+c*(v+f*dy)
        gx=x-grid.origin[0];gy=y-grid.origin[1]
        cols=np.floor((grid.c*gx+grid.s*gy)/grid.res).astype(int)
        rows=np.floor((-grid.s*gx+grid.c*gy)/grid.res).astype(int)
        if np.any(rows<0) or np.any(cols<0) or np.any(rows>=grid.grid.shape[0]) or np.any(cols>=grid.grid.shape[1]):return False
        values=grid.grid[rows,cols]
        if np.any(values<0) or np.any(values>=25):return False
    return True


def recovery_translations(grid,pose,target,distance,camera_stamps,now,
                          half_length=.395,half_width=.265,use_depth_obstacles=False):
    """Rank short, fully swept map-checked translations, never unknown space.

    Prefer progress toward the active target and room for replanning. The
    maximum centre-clearance bonus is bounded so distant open areas do not
    become arbitrary exploration objectives. Runtime collision checks remain
    necessary; this only selects a candidate for Nav2.
    """
    c,s=math.cos(pose[2]),math.sin(pose[2])
    before=math.dist(pose[:2],target)
    result=[]
    for name,dx,dy in (('backward',-distance,0.),('left',0.,distance),('right',0.,-distance)):
        cameras=required_cameras(dx,dy,0.)
        if use_depth_obstacles and camera_problems(now,camera_stamps,cameras):continue
        if not swept_translation_clear(grid,pose,dx,dy,half_length,half_width,margin=0.):continue
        xy=(pose[0]+c*dx-s*dy,pose[1]+s*dx+c*dy)
        cell=grid.cell(xy)
        if not grid.in_bounds(cell):continue
        clearance=float(grid.clearance[cell])
        progress=before-math.dist(xy,target)
        result.append({'direction':name,'dx':dx,'dy':dy,'xy':xy,'cameras':cameras,
                       'score':progress+.5*min(clearance,1.),'clearance_m':clearance})
    return sorted(result,key=lambda item:item['score'],reverse=True)
