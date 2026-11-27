"""Information-aware guidance only: never edits occupancy or issues motion."""
import math
import numpy as np
from scipy import ndimage
from .geometry import wrap
from .front_heading import departure_preference
from .exploration_retrace import route_retrace_distance
from .frontier_ranking import information_as_preference


def important_unknown(grid,minimum_area):
    """Physical area of connected unknown patches, cached on this map snapshot."""
    key=float(minimum_area)
    if getattr(grid,'unknown_area_key',None)!=key:
        labels,_=ndimage.label(grid.unknown)  # 4-connected: no corner-only passage.
        counts=np.bincount(labels.ravel())
        keep=counts*grid.res**2+1e-10>=minimum_area
        keep[0]=False
        grid.important_unknown=keep[labels]
        grid.unknown_area_key=key
    return grid.important_unknown


def signature(grid,cells):
    return frozenset((round(grid.world(c)[0]/.1),round(grid.world(c)[1]/.1)) for c in cells)


def sampled_route(route,max_length=3.,spacing=.4,max_samples=8):
    """Bounded future views; sampled points stay on the given polyline."""
    if not route:return []
    out=[tuple(route[0][:2])];travelled=0.;next_sample=spacing
    for a,b in zip(route,route[1:]):
        length=math.dist(a[:2],b[:2])
        if length<1e-9:continue
        while next_sample<=min(travelled+length,max_length)+1e-9:
            f=(next_sample-travelled)/length
            out.append((a[0]+f*(b[0]-a[0]),a[1]+f*(b[1]-a[1])))
            next_sample+=spacing
            if len(out)>=max_samples:return out
        travelled+=length
        if travelled>=max_length:break
    return out


def route_views(grid,ranking,route):
    """Predict first unknown returns of a planar lidar, respecting known walls.

    This is NOT a scan integration and never records a completed observation.
    Camera observations are not assumed to update the SLAM map.
    """
    cells=set()
    for xy in sampled_route(route):
        for angle in (0.,2*math.pi/3.,-2*math.pi/3.):
            cells.update(ranking.visible_unknown(grid,xy,angle))
    return signature(grid,cells)


def route_effort(grid,route,heading):
    points=sampled_route(route,max_length=6.,spacing=.3,max_samples=21)
    directions=[math.atan2(b[1]-a[1],b[0]-a[0]) for a,b in zip(points,points[1:]) if math.dist(a,b)>.05]
    angles=[heading,*directions]
    turns=sum(abs(wrap(b-a)) for a,b in zip(angles,angles[1:]))
    tight=[]
    for p in points:
        cell=grid.cell(p)
        if grid.in_bounds(cell):tight.append(max(0.,.40-float(grid.clearance[cell])))
    return turns,float(np.mean(tight)) if tight else 0.


def exploration_group(item):
    # Euclidean goal progress must not outrank new travel around a maze bend.
    return (item.get('route_retrace_tier',0),int(item.get('previously_visited',False)),
            item.get('information_tier',0),item.get('priority_tier',0),
            item.get('departure_tier',0))


def exploration_preference(item):
    return (*exploration_group(item),item.get('estimated_travel_s',0.)+item.get('score',0.),item['xy'])


class ExplorationGuidance:
    def init_exploration(self):
        self.exploration_enabled=bool(self.declare_parameter('information_aware_exploration',True).value)
        self.exploration_period=float(self.declare_parameter('frontier_decision_period_s',1.).value)
        self.exploration_turn_weight=float(self.declare_parameter('frontier_turn_weight',.35).value)
        self.exploration_tight_weight=float(self.declare_parameter('frontier_tight_weight',1.).value)
        if not .5<=self.exploration_period<=5. or not all(math.isfinite(v) and 0<=v<=5. for v in
                (self.exploration_turn_weight,self.exploration_tight_weight)):
            raise ValueError('invalid exploration guidance parameters')
        self.exploration_pose_history=[]
        self.exploration_history_revision=0
        self.guidance_cache=None;self.guidance_status={};self.exploration_candidate=None
        self.observation_cache=None

    def reset_exploration(self):
        self.exploration_pose_history=[]
        self.exploration_history_revision=0
        self.guidance_cache=None;self.guidance_status={};self.exploration_candidate=None
        self.observation_cache=None

    def observe_exploration_pose(self,pose):
        if pose is None or not all(math.isfinite(v) for v in pose):return
        history=getattr(self,'exploration_pose_history',[])
        if not history or math.dist(pose[:2],history[-1])>=.2:
            history.append(tuple(pose[:2]));self.exploration_pose_history=history[-1024:]
            self.exploration_history_revision=getattr(self,'exploration_history_revision',0)+1

    def radius_frontier_ready(self,pose,target,moved):
        from .waypoint_handover import near_waypoint_ready
        if not getattr(self,'balanced',False) or getattr(self,'passage_locked',False):return False
        if not -.05<=self.now()-self.map_stamp<=5.:return False
        grid,_=self.route_geometry()
        return near_waypoint_ready(grid,pose,(target.pose.position.x,target.pose.position.y),
            moved,self.handover_distance,self.handover_progress)

    def exploration_candidates(self,grid,robot,final,excluded,now,goal_available):
        ranking=self.frontier_ranking
        if not getattr(self,'exploration_enabled',False):
            return grid.candidates(robot[:2],final,excluded,ranking=ranking)
        # Cache only guidance. Pose/TF, local control and collision checks keep
        # their existing rates and always use their own current inputs.
        key=(self.map_generation,getattr(self,'exploration_history_revision',0),len(getattr(self,'exploration_pose_history',[])),tuple(final),tuple((round(x/.25),round(y/.25)) for x,y in excluded),
             round(robot[0]/.25),round(robot[1]/.25),round(robot[2]/.3),goal_available)
        cached=self.guidance_cache
        if cached and cached[0]==key and 0<=now-cached[1]<self.exploration_period:
            self.guidance_status={**cached[3],'guidance_cached':True}
            return [dict(x) for x in cached[2]]
        # Do not let novelty or an early top-24 limit erase the continuation
        # before actual-travel history has a chance to rank all approaches.
        discovery=information_as_preference(ranking)
        candidates=grid.candidates(robot[:2],final,excluded,limit=None,ranking=discovery,heading=robot[2])
        current_views=route_views(grid,ranking,[robot[:2]])
        history=getattr(self,'exploration_pose_history',[])
        for item in candidates:
            item['information_preference_only']=not getattr(ranking,'strict',True)
            route=grid.route_to(robot[:2],item['xy'])
            turns,tight=route_effort(grid,route,robot[2])
            item.update(route_turn_rad=turns,route_tightness_m=tight)
            departure,error=departure_preference(route,robot)
            item.update(departure_tier=departure,departure_error_rad=error)
            # A ranking estimate, not a promised duration. Include rotation
            # from current body yaw and all subsequent route heading changes.
            length=sum(math.dist(a[:2],b[:2]) for a,b in zip(route,route[1:]))
            item['estimated_travel_s']=length/.20+turns/.30
            item['score']+=self.exploration_turn_weight*turns+self.exploration_tight_weight*tight
            views=item.get('view_signature',frozenset())
            fraction=len(views-current_views)/len(views) if views else 1.
            gain=item.get('new_unknown_boundary_m',1.)*fraction
            item['incremental_unknown_boundary_m']=gain
            item['information_tier']=int(gain+1e-9<getattr(ranking,'min_new_boundary',.25))
            item['previously_visited']=any(math.dist(item['xy'],p)<.4 for p in history)
            retrace=route_retrace_distance(route,history,robot)
            item.update(route_retrace_m=retrace,route_retrace_tier=int(retrace>=.60))
            item['score']+=3.*int(item['previously_visited'])+2.*retrace
            item['selection_group']=exploration_group(item)
        candidates.sort(key=exploration_preference)
        # A temporary waypoint exclusion is not proof the corridor is a dead
        # end. If it alone hides the continuation, let Mission wait for retry
        # instead of sending the robot back through the visited maze.
        blocked_continuations=[]
        if excluded and candidates and not any(x['route_retrace_tier']==0 and not x['previously_visited'] for x in candidates):
            search_diagnostic=dict(getattr(grid,'candidate_diagnostics',{}))
            unrestricted=grid.candidates(robot[:2],final,(),limit=None,ranking=discovery,heading=robot[2])
            for item in unrestricted:
                if not any(math.dist(item['xy'],xy)<.55 for xy in excluded):continue
                if any(math.dist(item['xy'],p)<.4 for p in history):continue
                route=grid.route_to(robot[:2],item['xy'])
                if route_retrace_distance(route,history,robot)<.60:
                    blocked_continuations.append(item['xy'])
            grid.candidate_diagnostics=search_diagnostic
            if blocked_continuations:candidates=[]
        baseline=(grid.route_to(robot[:2],final) if goal_available else
                  grid.route_to(robot[:2],candidates[0]['xy']) if candidates else [])
        predicted=route_views(grid,ranking,baseline) if baseline else frozenset()
        kept=[];deferred=0
        for i,item in enumerate(candidates):
            views=item.get('view_signature',frozenset())
            covered=len(views&predicted)/len(views) if views else 0.
            item['predicted_route_coverage']=covered
            # Never remove the only route-opening target just because it is
            # visible from its OWN approach. Defer others, with no permanent mark.
            if covered>=.8 and (goal_available or i>0):deferred+=1
            else:kept.append(item)
        self.guidance_status={'guidance_cached':False,'candidates_kept':len(kept),
            'selection_policy':'new_travel_before_information',
            'selection_mode':('waiting_continuation_cooldown' if blocked_continuations else
                'continue' if kept and kept[0]['route_retrace_tier']==0 and not kept[0]['previously_visited'] else
                'return_fallback' if kept else 'no_candidates'),
            'blocked_continuation_count':len(blocked_continuations),
            'blocked_continuation_xy':[list(x) for x in blocked_continuations[:8]],
            'history_points':len(history),
            'history_anchor_distance_m':min((math.dist(robot[:2],p) for p in history),default=None),
            'continuation_candidates':sum(x.get('route_retrace_tier',0)==0 and not x.get('previously_visited',False) for x in kept),
            'return_candidates':sum(x.get('route_retrace_tier',0)>0 for x in kept),
            'candidate_summary_limit':24,
            'frontier_search':dict(getattr(grid,'candidate_diagnostics',{})),
            'candidates_deferred_route_view':deferred,'route_view_cells':len(predicted),
            'guidance_map_generation':self.map_generation,
            'ranked_candidates':[{'xy':list(x['xy']),**{k:x.get(k) for k in
                ('goal_progress_m','backtracking','new_unknown_boundary_m','incremental_unknown_boundary_m',
                 'previously_visited','route_retrace_m','route_retrace_tier','information_tier','information_preference_only','departure_tier','estimated_travel_s')}} for x in kept[:24]]}

        self.guidance_cache=(key,now,[dict(x) for x in kept],dict(self.guidance_status))
        return kept

    def frontier_observed(self,pose,initial,start,generation):
        """Early handover requires an ACTUAL later map, plus sustained travel."""
        item=getattr(self,'exploration_candidate',None)
        if not getattr(self,'exploration_enabled',False) or not item or initial is None:return False
        now=self.now()
        if now-start<2. or math.dist(pose[:2],initial[:2])<.25 or self.map_generation<=generation:return False
        cached=self.observation_cache
        if cached and cached[0]==self.map_generation:return cached[1]
        grid,_=self.route_geometry();views=item.get('view_signature',frozenset())
        if grid is None or not views:return False
        # A 10cm signature bin is observed only when EVERY covered map cell is
        # known; leaving map bounds or a shifted map cannot erase uncertainty.
        known=0
        for x,y in views:
            corners=[grid.cell((x*.1+dx,y*.1+dy)) for dx in (-.05,.05) for dy in (-.05,.05)]
            cells=((r,c) for r in range(min(p[0] for p in corners),max(p[0] for p in corners)+1)
                   for c in range(min(p[1] for p in corners),max(p[1] for p in corners)+1))
            if all(grid.in_bounds(c) and grid.grid[c]>=0 for c in cells):known+=1
        observed=known/len(views)>=.8 and (len(views)-known)*grid.res<self.frontier_ranking.min_new_boundary
        self.observation_cache=(self.map_generation,observed)
        self.guidance_status.update(actual_view_observed_fraction=known/len(views))
        return observed
