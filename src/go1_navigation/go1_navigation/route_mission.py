"""Validated pose selection and commitment to a passage until goal completion."""
import math
from nav2_msgs.action import ComputePathToPose
from .geometry import yaw,wrap
from .frontiers import FrontierMap
from .frontier_ranking import FrontierRanking
from .footprint_collision import FootprintCollision
from .route_geometry import pose_variants,preselection_clearance,path_is_tight,may_handover,effective_body_size


def path_poses(path):
    return [(p.pose.position.x,p.pose.position.y,yaw(p.pose.orientation)) for p in path.poses]


class RouteMission:
    def init_route_control(self):
        self.controller_profile=str(self.declare_parameter('controller_profile','dwb').value)
        if self.controller_profile not in ('mppi','dwb'):raise ValueError('controller_profile must be mppi or dwb')
        self.pose_validation=bool(self.declare_parameter('frontier_pose_validation',True).value)
        self.adaptive_clearance=bool(self.declare_parameter('frontier_adaptive_clearance',True).value)
        self.plan_checks=int(self.declare_parameter('frontier_max_plan_checks',4).value)
        self.frontier_ranking=self.make_frontier_ranking()
        if not 1<=self.plan_checks<=12:raise ValueError('invalid frontier planning budget')
        from pathlib import Path
        import yaml
        from ament_index_python.packages import get_package_share_directory
        nav=yaml.safe_load((Path(get_package_share_directory('go1_navigation'))/'config/nav2.yaml').read_text())['t5_nav']
        declared=(self.recovery_half_length,self.recovery_half_width)
        self.recovery_half_length,self.recovery_half_width=effective_body_size(nav,*declared)
        if any(abs(a-b)>1e-6 for a,b in zip(declared,(self.recovery_half_length,self.recovery_half_width))):
            self.get_logger().warning('T5 recovery geometry smaller than Nav2/StopZone; full sweep uses their largest envelope: '+str((self.recovery_half_length,self.recovery_half_width)))
        self.route_cache_key=None;self.route_map=None;self.route_collision=None
        self.plan_cache={};self.rejected_poses={};self.selected_path=None
        self.active_route=None;self.active_route_target=None;self.passage_locked=False
        self.pose_selection_failures=0;self.pose_failure_generation=None
        self.final_goal_value=None;self.route_check_generation=None

    def make_frontier_ranking(self):
        return FrontierRanking(min_unknown_area=float(self.declare_parameter('frontier_min_unknown_area_m2',.08).value),
            reject_low_information=bool(self.declare_parameter('frontier_reject_low_information',True).value),
            **{key:float(self.declare_parameter('frontier_'+name,default).value)
            for key,name,default in (('view_range','view_range_m',2.5),('view_fov','view_fov_rad',2.1),
                ('min_new_boundary','min_new_boundary_m',.25),('information_weight','information_weight',2.),
                ('goal_weight','goal_weight',.6),('backtrack_penalty','backtrack_penalty',1.5))})

    def route_geometry(self):
        if self.map is None:return None,None
        clearance=preselection_clearance(self.clearance,self.recovery_half_length,self.recovery_half_width,self.adaptive_clearance)
        key=(id(self.map),self.map_generation,clearance,self.recovery_half_length,self.recovery_half_width)
        if self.route_cache_key!=key:
            self.route_map=FrontierMap(self.map,clearance)
            self.route_collision=FootprintCollision(self.route_map,self.recovery_half_length,self.recovery_half_width)
            self.route_cache_key=key
        return self.route_map,self.route_collision

    def validated_path(self,path,target):
        if path is None or path.header.frame_id!='map' or len(path.poses)<2:return False
        grid,collision=self.route_geometry()
        if collision is None:return False
        poses=path_poses(path);t=(target.pose.position.x,target.pose.position.y,yaw(target.pose.orientation))
        if math.dist(poses[-1][:2],t[:2])>.18 or abs(wrap(poses[-1][2]-t[2]))>.35:return False
        return collision.path_clear([*poses,t])

    async def compute_path(self,target,goal):
        if not self.planner.server_is_ready():return None
        p=self.pose();now=self.now();t=target.pose
        key=(round(t.position.x/.05),round(t.position.y/.05),round(yaw(t.orientation)/.1))
        cached=self.plan_cache.get(key)
        if cached is not None and p is not None:
            stamp,start,path=cached
            if 0<=now-stamp<=2. and math.dist(p[:2],start[:2])<=.15 and self.validated_path(path,target):return path
        req=ComputePathToPose.Goal();req.goal=target;req.planner_id='GridBased';req.use_start=False
        send=self.planner.send_goal_async(req);handle=await self.wait(send,goal,5.)
        if handle is None:
            send.add_done_callback(lambda f:f.result().cancel_goal_async() if f.result() and f.result().accepted else None)
            return None
        if not handle.accepted:return None
        result=await self.wait(handle.get_result_async(),goal,8.)
        if result is None:handle.cancel_goal_async();return None
        if result.status!=4:return None
        from .turn_centerline import refine_path_message
        path,_=refine_path_message(result.result.path,self.map,
            (self.recovery_half_length,self.recovery_half_width),cancel=lambda:goal.is_cancel_requested)
        if path is None or not self.validated_path(path,target):return None
        if p is not None:self.plan_cache[key]=(self.now(),p,path)
        if len(self.plan_cache)>32:
            self.plan_cache={k:v for k,v in self.plan_cache.items() if self.now()-v[0]<=2.}
        return path

    async def select_frontier_pose(self,candidates,robot,goal):
        _,collision=self.route_geometry()
        if collision is None:return None
        checks=0
        for candidate in candidates:
            variants=pose_variants(candidate,robot)
            # The frontier centre can be clear while the nose projects into
            # unknown cells. Back the observation pose into known space.
            bearing=math.atan2(candidate['xy'][1]-robot[1],candidate['xy'][0]-robot[0])
            for offset in (.1,.2):
                xy=(candidate['xy'][0]-offset*math.cos(bearing),candidate['xy'][1]-offset*math.sin(bearing))
                if math.dist(xy,robot[:2])>=.2:variants.extend(pose_variants({**candidate,'xy':xy},robot))
            for pose in variants:
                key=tuple(round(v/.05) for v in pose)
                if self.rejected_poses.get(key,-1.)>self.now():continue
                if not collision.pose_clear(pose):continue
                view=candidate
                if hasattr(self,'frontier_ranking') and 'frontier' in candidate:
                    view=self.frontier_ranking.assess(self.route_map,{**candidate,'xy':pose[:2],'yaw':pose[2]},
                        robot[:2],(goal.request.pose.pose.position.x,goal.request.pose.pose.position.y))
                    if view is None:continue
                target=self.make_pose(pose[:2],pose[2])
                path=await self.compute_path(target,goal);checks+=1
                if path is not None:
                    self.selected_path=path;self.pose_selection_failures=0
                    self.pose_failure_generation=None
                    return {**view,'xy':pose[:2],'pose':target,'validated_path':path,'selected_yaw':pose[2]}
                self.rejected_poses[key]=self.now()+3.
                if checks>=self.plan_checks:break
            if checks>=self.plan_checks:break
        self.rejected_poses={k:t for k,t in self.rejected_poses.items() if t>self.now()}
        if self.pose_failure_generation!=self.map_generation:
            self.pose_selection_failures+=1;self.pose_failure_generation=self.map_generation
        return None

    def activate_route(self,target):
        self.active_route_target=target;self.passage_locked=False;self.route_check_generation=None
        self.active_route=self.selected_path if self.selected_path is not None and self.path_matches(self.selected_path,target) else None
        self.selected_path=None
        if self.active_route is not None:self.update_route_commitment()

    def update_route_commitment(self):
        path=self.active_route;p=self.pose()
        if path is None or p is None:return
        poses=path_poses(path)
        if not poses:return
        near=min(range(len(poses)),key=lambda i:math.dist(p[:2],poses[i][:2]))
        grid,_=self.route_geometry()
        if grid is not None and path_is_tight([p,*poses[near:]],grid,self.recovery_half_length,self.recovery_half_width):
            self.passage_locked=True

    def route_handover_ready(self,pose,target):
        if not self.pose_validation:return math.dist(pose[:2],(target.pose.position.x,target.pose.position.y))<=self.frontier_arrival
        t=(target.pose.position.x,target.pose.position.y,yaw(target.pose.orientation))
        return may_handover(pose,t,self.passage_locked,self.frontier_arrival)

    def accept_route_path(self,path):
        target=self.active_route_target
        if target is None or not self.path_matches(path,target) or not self.validated_path(path,target):return
        # Keep passage identity sticky. Replanning may update its feasible path,
        # but cannot unlock it and permit premature frontier handover.
        self.active_route=path;self.update_route_commitment()
