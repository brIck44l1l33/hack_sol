"""Observation-pose orientation from the known approach, never a velocity command."""
import math


def departure_preference(route,robot,lookahead=.35):
    """Prefer a route's actual first section, not the bearing to its endpoint."""
    if len(route)<2:return 3,math.pi
    previous=robot[:2];length=0.;point=None
    for q in route[1:]:
        distance=math.dist(previous,q[:2])
        if distance<1e-6:continue
        fraction=min(1.,max(0.,(lookahead-length)/distance))
        point=(previous[0]+fraction*(q[0]-previous[0]),previous[1]+fraction*(q[1]-previous[1]))
        length+=distance
        if length>=lookahead:break
        previous=q[:2]
    if point is None or math.dist(point,robot[:2])<.03:return 3,math.pi
    angle=math.atan2(point[1]-robot[1],point[0]-robot[0])-robot[2]
    error=abs(math.atan2(math.sin(angle),math.cos(angle)))
    return (0 if error<=math.pi/3 else 1 if error<=math.pi/2 else 2),error


def retreat_preference(item):
    """Try fresh front/side steps before reverse; failed directions lose priority."""
    name=item['direction']
    tier=0 if name in ('forward','forward_left','forward_right') else 1 if name in ('left','right') else 2
    return (int(item.get('repeat_penalty',0.)>=.30),tier,item.get('distance_m',0.),-item.get('score',0.))


def approach_yaw(route,fallback,lookback=.35):
    """Use the last straight part of the approach, not a chord through a corner."""
    if len(route)<2:return fallback
    if not all(len(p)>=2 and math.isfinite(p[0]) and math.isfinite(p[1]) for p in route):return fallback
    end=route[-1];previous=end;direction=None;distance=0.
    for point in reversed(route[:-1]):
        length=math.dist(point[:2],previous[:2])
        if length<1e-6:continue
        angle=math.atan2(previous[1]-point[1],previous[0]-point[0])
        if direction is not None and abs(math.atan2(math.sin(angle-direction),math.cos(angle-direction)))>1.:break
        direction=angle if direction is None else direction
        distance+=length;previous=point
        if distance>=lookback:break
    if direction is None or math.dist(previous[:2],end[:2])<1e-6:return fallback
    return math.atan2(end[1]-previous[1],end[0]-previous[0])


def observation_options(grid,candidate,robot):
    from .route_geometry import pose_variants
    route=grid.route_to(robot[:2],candidate['xy'])
    heading=approach_yaw(route,robot[2])
    # The desired heading must still pass the existing footprint tests. Keep
    # alternative yaw and current yaw for a pose that cannot turn in place.
    options=[(*candidate['xy'],heading),(*candidate['xy'],robot[2]),*pose_variants(candidate,robot)]
    return list(dict.fromkeys(options)),heading
