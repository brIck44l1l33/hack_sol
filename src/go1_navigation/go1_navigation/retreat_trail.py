"""Short reverse tracking of public odometry history; no obstacle admission."""
import math
from .geometry import wrap


class RetreatTrail:
    def __init__(self,limit=256):self.points=[];self.limit=limit
    def clear(self):self.points.clear()
    def add(self,pose):
        if len(pose)!=3 or not all(math.isfinite(v) for v in pose):return
        if (not self.points or math.dist(pose[:2],self.points[-1][:2])>=.02
            or abs(wrap(pose[2]-self.points[-1][2]))>=.03):
            self.points.append(tuple(pose));self.points=self.points[-self.limit:]
    def rewind(self,pose,reverse_index,snapshot_size):
        # Remove the part of the forward trail just undone by the return.
        # Otherwise the next retreat could lead back into the abandoned stuck pose.
        if snapshot_size!=len(self.points):return
        keep=max(1,min(len(self.points),snapshot_size-1-reverse_index))
        self.points=self.points[:keep];self.add(pose)

    def reverse_path(self):
        length=sum(math.dist(a[:2],b[:2]) for a,b in zip(self.points,self.points[1:]))
        return list(reversed(self.points)) if len(self.points)>=2 and length>=.04 else None


def retreat_velocity(path,pose,index,speed=.10):
    """Track the reversed polyline with 10cm lookahead and historical body yaw."""
    if not path or not all(math.isfinite(v) for v in pose):return (0.,0.,0.),index
    index=max(0,min(index,max(0,len(path)-2)))
    best=None
    for j in range(index,min(len(path)-1,index+32)):
        a,b=path[j],path[j+1];dx,dy=b[0]-a[0],b[1]-a[1];squared=dx*dx+dy*dy
        if squared<1e-12:continue
        f=max(0.,min(1.,((pose[0]-a[0])*dx+(pose[1]-a[1])*dy)/squared))
        error=(pose[0]-a[0]-f*dx)**2+(pose[1]-a[1]-f*dy)**2
        item=(error,j+f,j,f)
        if best is None or item<best:best=item
    target=path[-1]
    if best is not None:
        _,_,index,f=best;lookahead=.10
        for j in range(index,len(path)-1):
            a,b=path[j],path[j+1];length=math.dist(a[:2],b[:2])
            start=f if j==index else 0.
            remaining=length*(1.-start)
            if length>1e-9 and remaining>=lookahead:
                g=start+lookahead/length
                target=(a[0]+g*(b[0]-a[0]),a[1]+g*(b[1]-a[1]),wrap(a[2]+g*wrap(b[2]-a[2])))
                break
            lookahead-=remaining
    dx,dy=target[0]-pose[0],target[1]-pose[1];distance=math.hypot(dx,dy)
    velocity=min(speed,2*distance)
    if distance<=.015:vx=vy=0.
    else:
        c,s=math.cos(pose[2]),math.sin(pose[2])
        vx=velocity*(c*dx+s*dy)/distance;vy=velocity*(-s*dx+c*dy)/distance
    wz=max(-.2,min(.2,wrap(target[2]-pose[2])))
    return (vx,vy,wz),index
