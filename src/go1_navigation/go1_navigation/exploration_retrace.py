"""Soft preference against retracing actual recent travel, independent of body yaw."""
import math
import numpy as np


def route_retrace_distance(route,history,robot):
    """Estimate metres of recent trail undone in the first 2m of a candidate.

    This only ranks candidates; it does not assert collision freedom or forbid
    necessary backtracking. Stop matching when a route leaves the trail, or a
    crossing would require a discontinuous jump along history.
    """
    if len(route)<2 or len(history)<2:return 0.
    if not all(math.isfinite(v) for point in [robot,*route] for v in point[:2]):return 0.
    # Bound computation and ignore unrecorded gaps / large localization jumps.
    recent=[history[-1][:2]];length=0.
    for point in reversed(history[:-1]):
        step=math.dist(point[:2],recent[-1])
        if not math.isfinite(step) or step>1. or length+step>8.:break
        if step>.001:recent.append(point[:2]);length+=step
        if len(recent)>=80:break
    if len(recent)<2:return 0.
    points=np.asarray(recent[::-1],dtype=float)
    if not np.isfinite(points).all():return 0.
    delta=np.diff(points,axis=0);lengths=np.linalg.norm(delta,axis=1)
    arcs=np.r_[0.,np.cumsum(lengths)]

    def project(xy):
        fractions=np.clip(np.sum((np.asarray(xy[:2])-points[:-1])*delta,axis=1)/lengths**2,0.,1.)
        distances=np.linalg.norm(points[:-1]+fractions[:,None]*delta-np.asarray(xy[:2]),axis=1)
        # At an intersection, prefer the most recent equally close segment.
        indices=np.flatnonzero(distances<=float(distances.min())+.001);i=int(indices[-1])
        return float(distances[i]),float(arcs[i]+fractions[i]*lengths[i])

    distance,anchor=project(robot)
    if distance>.35:return 0.
    from .exploration import sampled_route
    samples=sampled_route(route,max_length=2.,spacing=.15,max_samples=15)
    previous=robot[:2];last_arc=anchor;back=0.;travelled=0.
    for point in samples[1:]:
        step=math.dist(previous,point);travelled+=step
        distance,arc=project(point)
        if distance>.30 or abs(arc-last_arc)>step+.30:break
        back=max(back,min(travelled,anchor-arc))
        previous=point;last_arc=arc
    return max(0.,back)
