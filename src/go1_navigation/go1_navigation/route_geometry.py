"""Pose choices, passage commitment and bounded local SE(2) corner search."""
import heapq
import math
import time
import numpy as np
from .geometry import wrap


def pose_variants(candidate,robot):
    xy=candidate['xy'];bearing=math.atan2(xy[1]-robot[1],xy[0]-robot[0])
    desired=candidate.get('yaw',bearing)
    result=[]
    for angle in (desired,bearing,robot[2],wrap(desired+math.pi)):
        angle=wrap(float(angle))
        if not any(abs(wrap(angle-p[2]))<.12 for p in result):result.append((xy[0],xy[1],angle))
    return result


def preselection_clearance(configured,half_length,half_width,adaptive=True):
    return min(configured,min(half_length,half_width)) if adaptive else configured


def path_is_tight(poses,grid,half_length,half_width):
    if len(poses)<2:return True
    origin=poses[0]
    for p in poses:
        if math.dist(origin[:2],p[:2])>1.:break
        if abs(wrap(p[2]-origin[2]))>.45:return True
        cell=grid.cell(p[:2])
        if not grid.in_bounds(cell) or grid.clearance[cell]<math.hypot(half_length,half_width)+.04:return True
    return False


def may_handover(pose,target,locked,distance=.15,yaw_tolerance=.20):
    # A locked passage completes through the native goal checker, not an early
    # handover by centre distance while the rest of the body is still turning.
    return (not locked and math.dist(pose[:2],target[:2])<=distance
            and abs(wrap(pose[2]-target[2]))<=yaw_tolerance)


def corner_goal(poses,current,heading,half_length,max_radius=1.):
    """A pose AFTER the turn, sufficiently far for the body to leave the bend."""
    if len(poses)<2:return None
    near=min(range(len(poses)),key=lambda i:math.dist(poses[i][:2],current[:2]))
    arc=0.;turn_arc=None;candidates=[]
    for i in range(near,len(poses)):
        if i>near:arc+=math.dist(poses[i][:2],poses[i-1][:2])
        if arc>1.6:break
        if .1<=math.dist(poses[i][:2],current[:2])<=max_radius:candidates.append((i,poses[i]))
        if turn_arc is None and abs(wrap(poses[i][2]-current[2]))>.45:turn_arc=arc
        if turn_arc is not None and arc-turn_arc>=half_length+.05:
            if math.dist(poses[i][:2],current[:2])<=max_radius:
                return (poses[i][0],poses[i][1],heading),poses[near:i+1]
            break
    # A short frontier can end at the bend. Complete a feasible pose there;
    # do not extend into unknown space just to clear a hypothetical gate.
    if not candidates:return None
    index,end=min(candidates,key=lambda item:abs(wrap(item[1][2]-heading))-.1*math.dist(item[1][:2],current[:2]))
    return (end[0],end[1],heading),poses[near:index+1]


def centered_corner_candidate(collision,poses,start,radius):
    """Use the same bend correction for the existing local corner search."""
    if not hasattr(collision,'grid') or not hasattr(collision.grid,'clearance'):return poses
    from .turn_centerline import center_turns
    centered,status=center_turns(poses,collision.grid,collision,budget=.12)
    if (centered is not None and status.get('state')=='centered'
        and all(math.dist(p[:2],start[:2])<=radius for p in centered)
        and sum(math.dist(a[:2],b[:2]) for a,b in zip(centered,centered[1:]))<=1.6):return centered
    return poses


def coupled_corner_path(collision,start,goal,guide=(),radius=1.,max_expansions=4000,time_budget=.8):
    """Use a valid lattice segment, then refine a bounded local holonomic search.

    Each edge may translate AND rotate. Search first at 5cm, then at 2.5cm;
    collision checks use the full continuous sweep with interpolation bounds.
    It is a bounded feasibility search, not an optimal/global path guarantee.
    """
    if math.dist(start[:2],goal[:2])>radius or not collision.pose_clear(start) or not collision.pose_clear(goal):return None
    direct=[start,*guide,goal]
    # Drop duplicate poses; retain same-XY poses if their yaw changes.
    clean=[]
    for p in direct:
        p=tuple(map(float,p))
        if not clean or math.dist(p[:2],clean[-1][:2])>1e-5 or abs(wrap(p[2]-clean[-1][2]))>1e-5:clean.append(p)
    if (len(clean)>1 and all(math.dist(p[:2],start[:2])<=radius for p in clean)
        and sum(math.dist(a[:2],b[:2]) for a,b in zip(clean,clean[1:]))<=1.6
        and collision.path_clear(clean)):return centered_corner_candidate(collision,clean,start,radius)
    deadline=time.monotonic()+time_budget
    for resolution in (.05,.025):
        phase_deadline=min(deadline,time.monotonic()+time_budget*(.55 if resolution==.05 else 1.))
        angular_step=math.pi/16;bins=32
        def pose(key):return (start[0]+key[0]*resolution,start[1]+key[1]*resolution,start[2]+key[2]*angular_step)
        def heuristic(p):return math.dist(p[:2],goal[:2])+.12*abs(wrap(goal[2]-p[2]))
        initial=(0,0,0);costs={initial:0.};parents={};queue=[(heuristic(start),0.,initial)]
        valid={initial:True};edges={};expanded=0
        while queue and expanded<max_expansions and time.monotonic()<phase_deadline:
            _,cost,key=heapq.heappop(queue)
            if cost!=costs[key]:continue
            p=pose(key);expanded+=1
            if math.dist(p[:2],goal[:2])<=max(.04,resolution) and abs(wrap(goal[2]-p[2]))<=.15:
                if collision.segment_clear(p,goal):
                    result=[goal,p]
                    while key in parents:key=parents[key];result.append(pose(key))
                    result.reverse();return centered_corner_candidate(collision,result,start,radius)
            for ix,iy in ((0,0),(1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
                for turn in (-1,0,1):
                    if ix==iy==turn==0:continue
                    new=(key[0]+ix,key[1]+iy,(key[2]+turn)%bins);q=pose(new)
                    if math.dist(q[:2],start[:2])>radius:continue
                    if new not in valid:valid[new]=collision.pose_clear(q)
                    if not valid[new]:continue
                    dx=q[0]-p[0];dy=q[1]-p[1];c,s=math.cos(p[2]),math.sin(p[2])
                    forward=c*dx+s*dy;side=-s*dx+c*dy
                    step=math.hypot(dx,dy)+.12*abs(turn)*angular_step+.25*abs(side)+.5*max(0.,-forward)
                    total=cost+step
                    if total>=costs.get(new,float('inf')):continue
                    edge=(key,new)
                    if edge not in edges:edges[edge]=collision.segment_clear(p,q)
                    if not edges[edge]:continue
                    parents[new]=key;costs[new]=total
                    heapq.heappush(queue,(total+1.15*heuristic(q),total,new))
        # Reserve a real chance for fine resolution, rather than declaring
        # that all possible poses are blocked after a coarse-grid failure.
        if time.monotonic()>=deadline:break
    return None


def effective_body_size(nav,half_length,half_width):
    """Use the largest active envelope; never under-check a larger Nav2 body."""
    import yaml
    lengths=[float(half_length)];widths=[float(half_width)]
    for name in ('local_costmap','global_costmap'):
        values=nav[name][name]['ros__parameters'];body=values['footprint']
        if isinstance(body,str):body=yaml.safe_load(body)
        padding=float(values.get('footprint_padding',0.))
        lengths.append(max(abs(float(p[0])) for p in body)+padding)
        widths.append(max(abs(float(p[1])) for p in body)+padding)
    points=nav['collision_monitor']['ros__parameters']['StopZone']['points']
    if isinstance(points,str):points=yaml.safe_load(points)
    lengths.append(max(abs(float(x)) for x in points[0::2]))
    widths.append(max(abs(float(y)) for y in points[1::2]))
    if not all(math.isfinite(v) and v>0 for v in (*lengths,*widths)):raise ValueError('invalid configured body')
    return max(lengths),max(widths)
