"""Full rectangle/cell collision using separating axes; no inflated cost shortcuts."""
import math
import numpy as np
from .geometry import wrap


class FootprintCollision:
    def __init__(self,grid,half_length,half_width):
        self.grid=grid;self.length=float(half_length);self.width=float(half_width)
        if min(self.length,self.width,grid.res)<=0:raise ValueError('invalid footprint/grid')

    def pose_clear(self,pose,margin=0.):
        if len(pose)!=3 or not all(math.isfinite(v) for v in (*pose,margin)) or margin<0:return False
        g=self.grid;dx=pose[0]-g.origin[0];dy=pose[1]-g.origin[1]
        x=g.c*dx+g.s*dy;y=-g.s*dx+g.c*dy
        angle=pose[2]-math.atan2(g.s,g.c);c,s=math.cos(angle),math.sin(angle)
        a,b=self.length+margin,self.width+margin
        ex=a*abs(c)+b*abs(s);ey=a*abs(s)+b*abs(c)
        height,width=g.grid.shape;res=g.res
        if x-ex<0 or y-ey<0 or x+ex>=width*res or y+ey>=height*res:return False
        c0=max(0,int(math.floor((x-ex-1e-10)/res)));c1=min(width-1,int(math.floor((x+ex)/res)))
        r0=max(0,int(math.floor((y-ey-1e-10)/res)));r1=min(height-1,int(math.floor((y+ey)/res)))
        window=g.grid[r0:r1+1,c0:c1+1]
        rows,cols=np.nonzero((window<0)|(window>=25))
        if not len(rows):return True
        ox=(cols+c0+.5)*res-x;oy=(rows+r0+.5)*res-y
        half=res/2.;projection=half*(abs(c)+abs(s))
        intersects=((np.abs(ox)<=ex+half+1e-10)&(np.abs(oy)<=ey+half+1e-10)&
                    (np.abs(c*ox+s*oy)<=a+projection+1e-10)&
                    (np.abs(-s*ox+c*oy)<=b+projection+1e-10))
        return not bool(np.any(intersects))

    def segment_clear(self,a,b):
        if not all(math.isfinite(v) for v in (*a,*b)):return False
        distance=math.dist(a[:2],b[:2]);angle=wrap(b[2]-a[2])
        steps=max(1,math.ceil(distance/.025),math.ceil(abs(angle)/.04))
        # Cover motion BETWEEN samples as well as occupied cell area. Each
        # corner moves at most this much from its nearest interpolation sample.
        margin=(distance+math.hypot(self.length,self.width)*abs(angle))/(2*steps)
        for f in np.linspace(0.,1.,steps+1):
            p=(a[0]+f*(b[0]-a[0]),a[1]+f*(b[1]-a[1]),a[2]+f*angle)
            if not self.pose_clear(p,margin):return False
        return True

    def path_clear(self,poses):
        if not poses or not self.pose_clear(poses[0]):return False
        return all(self.segment_clear(a,b) for a,b in zip(poses,poses[1:]))
