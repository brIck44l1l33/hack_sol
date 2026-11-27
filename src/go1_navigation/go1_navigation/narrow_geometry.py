"""Straight passage guidance from known occupancy, with full swept-body proof."""
import math
import numpy as np
from .geometry import wrap
from .rrt_local import densify


def smooth_centre_entry(robot,heading,sections):
    """Ramp lateral slope gently and make body yaw follow the local tangent."""
    c,s=math.cos(heading),math.sin(heading)
    xs=[x for x,_ in sections]
    ys=[-(v['xy'][0]-robot[0])*s+(v['xy'][1]-robot[1])*c for _,v in sections]
    slope=math.tan(wrap(robot[2]-heading))
    y=0.;previous_x=0.;poses=[tuple(robot)];entry_index=None
    count=max(1,math.ceil(xs[-1]/.04))
    for x in np.linspace(0.,xs[-1],count+1)[1:]:
        dx=float(x)-previous_x;desired=float(np.interp(x,xs,ys))
        wanted=max(-.20,min(.20,2.5*(desired-y)))
        updated=slope+max(-.40*dx,min(.40*dx,wanted-slope))
        y+=(slope+updated)*dx/2.;slope=updated
        pose=(robot[0]+x*c-y*s,robot[1]+x*s+y*c,wrap(heading+math.atan(slope)))
        poses.append(pose);previous_x=float(x)
        if entry_index is None and x>=.2 and abs(y-desired)<.02 and abs(wrap(pose[2]-heading))<.05:
            entry_index=len(poses)-1
    return poses,entry_index if entry_index is not None else len(poses)-1


def path_reference(poses,robot,near=0):
    """Continuous segment projection: sampling distance is not cross-track error."""
    choices=[]
    for i in range(max(0,near-1),min(len(poses)-1,near+12)):
        a,b=poses[i],poses[i+1];dx,dy=b[0]-a[0],b[1]-a[1];length=dx*dx+dy*dy
        f=max(0.,min(1.,((robot[0]-a[0])*dx+(robot[1]-a[1])*dy)/length)) if length>1e-12 else 0.
        q=(a[0]+f*dx,a[1]+f*dy,wrap(a[2]+f*wrap(b[2]-a[2])))
        choices.append((math.dist(robot[:2],q[:2]),i+1,q))
    if not choices:return near,math.dist(robot[:2],poses[-1][:2]),abs(wrap(robot[2]-poses[-1][2]))
    distance,index,reference=min(choices,key=lambda v:(v[0],-v[1]))
    return index,distance,abs(wrap(robot[2]-reference[2]))


def cross_section(grid,xy,heading,reach=None):
    """Both walls must be observed occupied cells; unknown is not a wall/free ray."""
    if reach is None:reach=math.hypot(*grid.grid.shape)*grid.res
    normal=(-math.sin(heading),math.cos(heading));distances=[]
    step=min(.025,grid.res/2.)
    for sign in (-1,1):
        hit=None
        for distance in np.arange(0.,reach+step/2.,step):
            cell=grid.cell((xy[0]+sign*normal[0]*distance,xy[1]+sign*normal[1]*distance))
            if not (0<=cell[0]<grid.grid.shape[0] and 0<=cell[1]<grid.grid.shape[1]):return None
            value=grid.grid[cell]
            if value<0:return None
            if value>=25:
                # Use the last free sample, not the occupied cell centre.
                hit=max(0.,float(distance)-step);break
        if hit is None:return None
        distances.append(hit)
    right,left=distances
    shift=(left-right)/2.
    return {'width':right+left,'xy':(xy[0]+normal[0]*shift,xy[1]+normal[1]*shift)}


def measured_passage_heading(grid,robot,guide,half):
    """Fit a locally stable two-wall midline; no global-axis assumption."""
    centres=[];width=None
    for x in np.arange(.2,1.101,.15):
        xy=(robot[0]+x*math.cos(guide),robot[1]+x*math.sin(guide))
        section=cross_section(grid,xy,guide,reach=1.2)
        if section is None:break
        if not 2*half[1]+.02<=section['width']<=2*half[1]+.35:break
        if width is not None and abs(section['width']-width)>max(.10,2*grid.res):break
        width=section['width'] if width is None else width
        centres.append(section['xy'])
    if len(centres)<3 or math.dist(centres[0],centres[-1])<.35:return guide
    points=np.asarray(centres);_,_,axes=np.linalg.svd(points-points.mean(axis=0),full_matrices=False)
    direction=axes[0]
    if direction@[math.cos(guide),math.sin(guide)]<0:direction=-direction
    heading=math.atan2(direction[1],direction[0])
    return heading if abs(wrap(heading-guide))<=.35 else guide


def passage_plan(grid,collision,robot,route,half,max_width=0.,lookahead=1.8):
    """Return a forward, centred local segment; None never means unreachable.

    Corners, one-sided obstacles and unknown space stay with normal navigation.
    The plan is not an escape permission and never edits any costmap.
    """
    if len(route)<2:return None,'no_route'
    near=min(range(len(route)),key=lambda i:math.dist(robot[:2],route[i][:2]))
    if math.dist(robot[:2],route[near][:2])>.25:return None,'route_far'
    points=[tuple(robot[:2])];length=0.
    for q in route[near+1:]:
        q=tuple(q[:2]);d=math.dist(points[-1],q)
        if d<1e-6:continue
        if length+d>lookahead:
            f=(lookahead-length)/d
            points.append(tuple(a+f*(b-a) for a,b in zip(points[-1],q)));length=lookahead;break
        points.append(q);length+=d
    if length<.5:return None,'short_route'
    # Estimate a forward axis over >=0.5m, not the yaw of a staircase grid edge.
    tip=next((q for q in points[1:] if math.dist(robot[:2],q)>=.5),points[-1])
    angle=math.atan2(tip[1]-robot[1],tip[0]-robot[0])
    angle=measured_passage_heading(grid,robot,angle,half);c,s=math.cos(angle),math.sin(angle)
    if abs(wrap(angle-robot[2]))>.65:return None,'needs_normal_approach'
    projected=[((q[0]-robot[0])*c+(q[1]-robot[1])*s,
                -(q[0]-robot[0])*s+(q[1]-robot[1])*c) for q in points]
    straight=[];truncated=False
    for x,y in projected:
        if abs(y)>.18 or (straight and x<straight[-1][0]-.03):
            truncated=True;break
        straight.append((x,y))
    projected=straight
    if not projected or projected[-1][0]<.5:return None,'route_bends'
    extent=min(lookahead,projected[-1][0]);sections=[]
    minimum_width=2*half[1]+.02
    for x in np.arange(.2,extent+.001,.1):
        xy=(robot[0]+x*c,robot[1]+x*s)
        section=cross_section(grid,xy,angle)
        if section is not None and section['width']<minimum_width:return None,'insufficient_width'
        sections.append((float(x),section))
    tight=[i for i,(x,v) in enumerate(sections) if v and minimum_width<=v['width'] and (max_width==0 or v['width']<=max_width)]
    if not tight:return None,'no_two_sided_passage'
    first=tight[0];last=first
    while last+1<len(sections) and sections[last+1][1] is not None:
        last+=1
    if last-first<2:return None,'passage_too_short'
    # Commit only the measured, straight part; long corridors use bounded chunks.
    selected=sections[first:last+1]
    centres=[v['xy'] for _,v in selected]
    jump=next((i+1 for i,(a,b) in enumerate(zip(centres,centres[1:])) if math.dist(a,b)>.18),None)
    if jump is not None:
        selected=selected[:jump];centres=centres[:jump];truncated=True
        if len(selected)<3:return None,'centreline_jumps'
    # A later bend / notch must not veto an earlier straight safe chunk.
    # Back off the end if the full body or its stopping sweep reaches the bend.
    failure='swept_body_blocked'
    while len(selected)>=3:
        poses,entry_index=smooth_centre_entry(robot,angle,selected)
        end=poses[-1];stop=(end[0]+.08*math.cos(end[2]),end[1]+.08*math.sin(end[2]),end[2])
        if collision.path_clear(poses):
            if collision.segment_clear(end,stop):break
            failure='no_stopping_room'
        selected=selected[:-2];truncated=True
    else:return None,failure
    arc=sum(math.dist(a[:2],b[:2]) for a,b in zip(poses,poses[1:]))
    if arc>2.2:return None,'path_too_long'
    return {'poses':poses,'heading':angle,'width_m':min(v['width'] for _,v in selected),
            'length_m':arc,'entry':list(poses[entry_index]),'entry_index':entry_index,'exit':list(end),'stopping_pose':stop,
            'segment_shortened':truncated},'ready'
