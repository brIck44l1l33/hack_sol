"""Bounded local RRT-Connect in SE(2). No negative reachability certificates.

Independent small implementation, not an OMPL binding. Every accepted edge
uses the supplied full-body sweep validator, including all shortcut edges.
"""
import math
import random
import time
import numpy as np
from .geometry import wrap
from .egress_geometry import rectangle_distance
from .footprint_collision import FootprintCollision


class SceneCollision(FootprintCollision):
    """Known occupancy cells plus a snapshot of real scan/depth hits in map."""
    def __init__(self,scene):
        super().__init__(scene['grid'],*scene['half'])
        tx,ty,angle=scene['map_from_odom'];c,s=math.cos(angle),math.sin(angle)
        points=np.asarray(scene['points'],dtype=float).reshape(-1,2)
        self.points=points@np.array([[c,s],[-s,c]])+np.array([tx,ty])

    def pose_clear(self,pose,margin=0.):
        if not super().pose_clear(pose,margin):return False
        distances=rectangle_distance(self.points,pose,(self.length+margin,self.width+margin))
        return bool(np.isfinite(distances).all() and np.all(distances>1e-8))


def facing_edge(a,b,max_slip=.55):
    """Forward-facing preference made a constraint for local repair only."""
    if math.dist(a[:2],b[:2])<1e-6:return True
    heading=math.atan2(b[1]-a[1],b[0]-a[0])
    return max(abs(wrap(heading-a[2])),abs(wrap(heading-b[2])))<=max_slip


def route_window(poses,current,radius=1.,distance=.65):
    """An ahead point on the SAME route, with its outgoing forward tangent."""
    if len(poses)<2 or not all(math.isfinite(v) for p in [current,*poses] for v in p):return None
    near=min(range(len(poses)),key=lambda i:math.dist(current[:2],poses[i][:2]))
    if math.dist(current[:2],poses[near][:2])>.3:return None
    segments=[];arc=0.;first_heading=None;turn_arc=None
    for i in range(near,len(poses)-1):
        a,b=poses[i],poses[i+1];length=math.dist(a[:2],b[:2])
        if length<1e-6:continue
        heading=math.atan2(b[1]-a[1],b[0]-a[0])
        if first_heading is None:first_heading=heading
        if turn_arc is None and abs(wrap(heading-first_heading))>.55:turn_arc=arc
        segments.append((a,b,length,heading,arc));arc+=length
        if arc>=1.6:break
    if not segments:return None
    # Clear a nearby bend rather than repeatedly selecting its inner vertex.
    desired=max(distance,turn_arc+.35) if turn_arc is not None and turn_arc<=.8 else distance
    guide=[tuple(current)];end=None
    for a,b,length,heading,offset in segments:
        fraction=min(1.,max(0.,(desired-offset)/length))
        q=(a[0]+fraction*(b[0]-a[0]),a[1]+fraction*(b[1]-a[1]),heading)
        if math.dist(current[:2],q[:2])>radius:
            # Clip by bisection along this route segment, not toward the goal chord.
            lo=0.;hi=fraction
            if math.dist(current[:2],a[:2])>radius:break
            for _ in range(20):
                f=(lo+hi)/2.;xy=(a[0]+f*(b[0]-a[0]),a[1]+f*(b[1]-a[1]))
                if math.dist(current[:2],xy)<=radius:lo=f
                else:hi=f
            q=(a[0]+lo*(b[0]-a[0]),a[1]+lo*(b[1]-a[1]),heading)
            if math.dist(current[:2],q[:2])>=.25:end=q;guide.append(q)
            break
        guide.append((a[0],a[1],heading));guide.append(q)
        if math.dist(current[:2],q[:2])>=.25:end=q
        if offset+length>=desired:break
    return (end,guide) if end is not None else None



def densify(path,step=.04,angle_step=.08):
    out=[path[0]]
    for a,b in zip(path,path[1:]):
        turn=wrap(b[2]-a[2]);n=max(1,math.ceil(math.dist(a[:2],b[:2])/step),math.ceil(abs(turn)/angle_step))
        for k in range(1,n+1):
            f=k/n;out.append((a[0]+f*(b[0]-a[0]),a[1]+f*(b[1]-a[1]),wrap(a[2]+f*turn)))
    return out


def gentle_bend(start,goal,offset):
    """Small quadratic bow, with yaw following its local translation tangent."""
    dx,dy=goal[0]-start[0],goal[1]-start[1];length=math.hypot(dx,dy)
    if length<.1:return []
    control=((start[0]+goal[0])/2.-2*offset*dy/length,
             (start[1]+goal[1])/2.+2*offset*dx/length)
    samples=[]
    for k in range(17):
        f=k/16.;x=(1-f)**2*start[0]+2*f*(1-f)*control[0]+f*f*goal[0]
        y=(1-f)**2*start[1]+2*f*(1-f)*control[1]+f*f*goal[1]
        ux=(1-f)*(control[0]-start[0])+f*(goal[0]-control[0])
        uy=(1-f)*(control[1]-start[1])+f*(goal[1]-control[1])
        samples.append((x,y,math.atan2(uy,ux)))
    return [start,*samples,goal]


def rrt_connect(collision,start,goal,guide=(),radius=1.,max_iterations=700,
                time_budget=.35,seed=0,cancel=None,gentle=True):
    """Return a checked local path or None (unknown), never 'unreachable'."""
    stats={'method':'rrt_connect_se2','iterations':0,'seed':int(seed),'status':'not_found'}
    if (not all(math.isfinite(v) for v in (*start,*goal,radius,time_budget))
        or not 0<radius<=1. or not 0<time_budget<=.8 or not 0<max_iterations<=2000):
        stats['status']='invalid_input';return None,stats
    start=tuple(start);goal=tuple(goal);deadline=time.monotonic()+time_budget
    def stopped():return time.monotonic()>=deadline or (cancel is not None and cancel())
    def inside(p):return math.dist(start[:2],p[:2])<=radius+1e-9
    def edge(a,b):return inside(a) and inside(b) and facing_edge(a,b) and collision.segment_clear(a,b)
    def valid(path):return all(edge(a,b) for a,b in zip(path,path[1:]))
    def finish(path,method):
        # Validate shortcuts under exactly the same motion constraints.
        clean=[path[0]];i=0
        while i<len(path)-1:
            j=i+1
            if not stopped():
                for k in range(len(path)-1,i+1,-1):
                    if stopped():break
                    if edge(path[i],path[k]):j=k;break
            clean.append(path[j]);i=j
        length=sum(math.dist(a[:2],b[:2]) for a,b in zip(clean,clean[1:]))
        if length>1.6:stats['status']='path_too_long';return None,stats
        if cancel is not None and cancel():stats['status']='canceled_or_budget';return None,stats
        stats.update(status='found',source=method,length_m=length,nodes=len(clean))
        return densify(clean),stats
    if stopped():stats['status']='canceled_or_budget';return None,stats
    if not inside(goal) or not collision.pose_clear(start) or not collision.pose_clear(goal):
        stats['status']='endpoint_not_clear';return None,stats
    if edge(start,goal):return finish([start,goal],'direct')
    if guide and not stopped():
        candidate=[start,*guide,goal]
        if valid(candidate):return finish(candidate,'route')
    # Prefer centimetre-scale deterministic bows to a random detour. Reserve
    # most of the deadline for RRT when small corrections do not fit.
    gentle_deadline=min(deadline,time.monotonic()+time_budget*.25)
    if gentle:
        for offset in (.05,-.05,.10,-.10,.15,-.15,.20,-.20):
            if stopped() or time.monotonic()>=gentle_deadline:break
            candidate=gentle_bend(start,goal,offset)
            if candidate and valid(candidate):return finish(candidate,'gentle_bend')
    rng=random.Random(seed);trees=[([start],[-1]),([goal],[-1])]
    def metric(a,b):return math.dist(a[:2],b[:2])+.22*abs(wrap(a[2]-b[2]))
    def extend(tree,target,reverse):
        nodes,parents=tree;i=min(range(len(nodes)),key=lambda j:metric(nodes[j],target));a=nodes[i]
        distance=math.dist(a[:2],target[:2]);turn=wrap(target[2]-a[2])
        if distance<.001 and abs(turn)<.001:
            if a==tuple(target):return i,True
            if not (edge(target,a) if reverse else edge(a,target)):return None,False
            nodes.append(tuple(target));parents.append(i);return len(nodes)-1,True
        if distance>.005:
            bearing=wrap(math.atan2(target[1]-a[1],target[0]-a[0])+(math.pi if reverse else 0.))
            delta=wrap(bearing-a[2])
            if abs(delta)>.4:b=(a[0],a[1],wrap(a[2]+max(-.25,min(.25,delta))))
            else:
                f=min(1.,.12/distance)
                # Turn gradually toward the translation tangent, then goal yaw.
                desired=target[2] if distance<.12 else bearing
                dyaw=max(-.2,min(.2,wrap(desired-a[2])))
                b=(a[0]+f*(target[0]-a[0]),a[1]+f*(target[1]-a[1]),wrap(a[2]+dyaw))
        else:b=(a[0],a[1],wrap(a[2]+max(-.25,min(.25,turn))))
        if not (edge(b,a) if reverse else edge(a,b)):return None,False
        if metric(a,b)<1e-6:return None,False
        nodes.append(b);parents.append(i);index=len(nodes)-1
        reached=b==tuple(target)
        if not reached and metric(b,target)<.15 and (edge(target,b) if reverse else edge(b,target)):
            nodes.append(tuple(target));parents.append(index);index=len(nodes)-1;reached=True
        return index,reached
    def chain(tree,index):
        nodes,parents=tree;path=[]
        while index>=0:path.append(nodes[index]);index=parents[index]
        return list(reversed(path))
    for iteration in range(max_iterations):
        if stopped():break
        stats['iterations']=iteration+1;side=iteration%2
        if rng.random()<.25:sample=trees[1-side][0][rng.randrange(len(trees[1-side][0]))]
        elif guide and rng.random()<.5:
            p=guide[rng.randrange(len(guide))];sample=(p[0]+rng.uniform(-.2,.2),p[1]+rng.uniform(-.2,.2),wrap(p[2]+rng.uniform(-.4,.4)))
        else:
            angle=rng.uniform(-math.pi,math.pi);length=radius*math.sqrt(rng.random())
            sample=(start[0]+length*math.cos(angle),start[1]+length*math.sin(angle),rng.uniform(-math.pi,math.pi))
        index,_=extend(trees[side],sample,bool(side))
        if index is None:continue
        target=trees[side][0][index]
        for _ in range(30):
            if stopped():break
            other,reached=extend(trees[1-side],target,not bool(side))
            if other is None:break
            if reached:
                left=chain(trees[side],index);right=chain(trees[1-side],other)
                path=left+list(reversed(right))[1:] if side==0 else right+list(reversed(left))[1:]
                # Every edge was checked in the execution direction.
                return finish(path,'rrt_connect')
    stats['status']='canceled_or_budget' if stopped() else 'not_found'
    return None,stats
