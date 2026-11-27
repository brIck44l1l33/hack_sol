"""2D navigation baseline with non-blocking exploration guidance and stall recovery."""
import math
from .geometry import yaw
from .route_mission import RouteMission,path_poses
from .route_geometry import pose_variants
from .exploration import ExplorationGuidance
from .front_heading import observation_options
from .frontier_ranking import information_as_preference


class BalancedMission(ExplorationGuidance,RouteMission):
    def init_route_control(self):
        self.balanced=bool(self.declare_parameter('balanced_navigation',True).value)
        super().init_route_control()
        if self.balanced:self.frontier_ranking.strict=False
        from pathlib import Path
        from ament_index_python.packages import get_package_share_directory
        self.frontier_tree=str(Path(get_package_share_directory('go1_navigation'))/'config/navigate_frontier.xml')
        self.carried_tree=None
        self.init_exploration()

    async def reachable_goal(self,target,goal):
        if not self.balanced:return await super().compute_path(target,goal) is not None
        p=self.pose();grid,_=self.route_geometry()
        if p is None or grid is None:return False
        # Reachability is an estimate. Only the ordinary Nav2 action plans and
        # drives; a second ComputePath client cannot preempt its planner goals.
        return grid.route_distance(p[:2],(target.pose.position.x,target.pose.position.y)) is not None

    async def select_frontier_pose(self,candidates,robot,goal):
        if not self.balanced:return await super().select_frontier_pose(candidates,robot,goal)
        grid,collision=self.route_geometry()
        if grid is None or collision is None:return None
        native_fallback=None
        active_tier=None
        for candidate in candidates:
            tier=candidate.get('selection_group',(candidate.get('priority_tier',0),candidate.get('departure_tier',0)))
            # A rear endpoint must not displace an admissible front endpoint
            # just because its raw SLAM footprint happens to look cleaner.
            if active_tier is not None and tier!=active_tier and native_fallback is not None:
                self.selected_path=None;self.pose_selection_failures=0;self.pose_failure_generation=None
                return native_fallback
            active_tier=tier
            options,approach_heading=observation_options(grid,candidate,robot)
            for offset in (.1,.2):
                angle=math.atan2(candidate['xy'][1]-robot[1],candidate['xy'][0]-robot[0])
                xy=(candidate['xy'][0]-offset*math.cos(angle),candidate['xy'][1]-offset*math.sin(angle))
                if math.dist(xy,robot[:2])>=.2:
                    variants,_=observation_options(grid,{**candidate,'xy':xy},robot);options.extend(variants)
            for pose in options:
                cell=grid.cell(pose[:2])
                if not grid.in_bounds(cell) or not grid.safe[cell]:continue
                view=candidate
                if 'frontier' in candidate:
                    ranking=(information_as_preference(self.frontier_ranking) if candidate.get('information_preference_only')
                             else self.frontier_ranking)
                    view=ranking.assess(grid,{**candidate,'xy':pose[:2],'yaw':pose[2]},
                        robot[:2],(goal.request.pose.pose.position.x,goal.request.pose.pose.position.y))
                    if view is None:continue
                target=self.make_pose(pose[:2],pose[2])
                choice={**view,'xy':pose[:2],'pose':target,'selected_yaw':pose[2],
                        'preferred_approach_yaw':approach_heading,'heading_preference':'path_approach',
                        'goal_precheck':'endpoint_free' if collision.pose_clear(pose) else 'native_costmap'}
                if native_fallback is None or (pose[:2]==tuple(candidate['xy']) and
                    abs(math.atan2(math.sin(pose[2]-robot[2]),math.cos(pose[2]-robot[2])))<.01):
                    native_fallback=choice
                if choice['goal_precheck']=='endpoint_free':
                    self.selected_path=None;self.pose_selection_failures=0;self.pose_failure_generation=None
                    return choice
        # Uncertain occupancy near a frontier does not create a second,
        # stricter path planner. DWB footprint checks and CollisionMonitor
        # remain active and may refuse motion; no command bypass is used.
        if native_fallback is not None:
            self.selected_path=None;self.pose_selection_failures=0;self.pose_failure_generation=None
        elif self.pose_failure_generation!=self.map_generation:
            # A succession of infeasible endpoints must reach the bounded
            # retry/recovery path, not wait forever with a constant zero count.
            self.pose_selection_failures+=1;self.pose_failure_generation=self.map_generation
        return native_fallback

    def update_route_commitment(self):
        if not self.balanced:return super().update_route_commitment()
        # Stable target for this leg; normal controllers retain authority to
        # turn. Passage heuristics must not add a terminal-yaw requirement.
        self.passage_locked=False

    def route_handover_ready(self,pose,target):
        if not self.balanced:return super().route_handover_ready(pose,target)
        return math.dist(pose[:2],(target.pose.position.x,target.pose.position.y))<=self.frontier_arrival

    def accept_route_path(self,path):
        if not self.balanced:return super().accept_route_path(path)
        if self.active_route_target is None or not self.path_matches(path,self.active_route_target):return
        if path.header.frame_id!='map' or len(path.poses)<2:return
        if not all(math.isfinite(v) for p in path_poses(path) for v in p):return
        self.active_route=path
