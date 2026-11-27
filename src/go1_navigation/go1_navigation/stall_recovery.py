"""Recovery admission from observed standstill, never a future path heuristic."""
import math
from collections import deque
from statistics import median
from .fuzzy_recovery import clearance_features
from .egress_runtime import Raster
from .geometry import yaw,wrap


class ConfirmedStandstill:
    def __init__(self,hold=3.):self.hold=hold;self.samples=deque(maxlen=100);self.last_progress=None

    def observe(self,now,pose,attempting,blocked,healthy=True):
        if (not healthy or not attempting or not blocked or pose is None or len(pose)!=3
            or not all(math.isfinite(v) for v in (*pose,now))):
            self.samples.clear();return False
        if self.samples and (now<self.samples[-1][0] or now-self.samples[-1][0]>.4):self.samples.clear()
        if not self.samples or now-self.samples[-1][0]>=.09:self.samples.append((now,tuple(pose)))
        while len(self.samples)>1 and now-self.samples[1][0]>=self.hold:self.samples.popleft()
        if not self.samples or now-self.samples[0][0]<self.hold-.05:return False
        early=[p for t,p in self.samples if t<=self.samples[0][0]+.5]
        late=[p for t,p in self.samples if t>=now-.5]
        def centre(points):return (median(p[0] for p in points),median(p[1] for p in points))
        first=self.samples[0][1][2]
        def heading(points):return median(math.atan2(math.sin(p[2]-first),math.cos(p[2]-first)) for p in points)
        if math.dist(centre(early),centre(late))>=.01-1e-9 or abs(heading(late)-heading(early))>=.025-1e-9:
            self.last_progress=now;last=self.samples[-1];self.samples.clear();self.samples.append(last);return False
        return True


class EscapeCostmap(Raster):
    def __init__(self,msg):
        super().__init__(msg);self.frame=msg.header.frame_id
        self.stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        if self.frame not in ('map','odom'):raise ValueError('unsupported_costmap_frame')

    def at_map(self,xy,scene):
        if self.frame=='odom':
            tx,ty,angle=scene['map_from_odom'];c,s=math.cos(angle),math.sin(angle)
            x,y=xy[0]-tx,xy[1]-ty;xy=(c*x+s*y,-s*x+c*y)
        row,col=self.cell(xy)
        if not 0<=row<self.grid.shape[0] or not 0<=col<self.grid.shape[1]:return None
        value=int(self.grid[row,col]);return value if 0<=value<=100 else None


def acceptable_escape_cost(surface,scene,start,end,gain,room,free_sweep=False):
    if surface is None:return False,'costmap_unavailable'
    before=surface.at_map(start[:2],scene);after=surface.at_map(end[:2],scene)
    if before is None or after is None:return False,'costmap_unknown_or_outside'
    if after>=99:return False,'endpoint_in_inscribed_or_lethal_cost'
    if free_sweep:
        # Caller already proved the full rectangle sweep and stopping room.
        # The scalar clearance feature uses conservative cell discs and is a
        # ranking hint, not a second, larger collision envelope.
        if not all(math.isfinite(x) for x in (gain,room)):return False,'invalid_clearance_features'
        return True,'known_free_sweep_soft_cost_allowed'
    if room<.02:return False,'endpoint_clearance_below_2cm'
    if after>before:return False,'endpoint_cost_increases'
    if before>=10 and after>=before:return False,'endpoint_does_not_leave_high_cost'
    if gain<.005:return False,'endpoint_does_not_increase_clearance'
    return True,'lower_cost_clear_exit'


class StallRecovery:
    def init_stall_recovery(self):
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import OccupancyGrid
        from std_msgs.msg import Bool
        from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
        self.recovery_only_when_stuck=bool(self.declare_parameter('recovery_only_when_stuck',True).value)
        self.confirmed_stall=False;self.stall_evidence={};self.escape_costmap=None
        self.nav_request=None;self.nav_request_stamp=-1.;self.stall_scene_stamp=-1.;self.stall_scene_result=None
        self.create_subscription(Twist,'/t5/cmd_nav',self.on_stall_command,10)
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid,'/t5_nav/local_costmap/costmap',self.on_escape_costmap,qos)
        self.create_subscription(Bool,'/go1_ready',lambda msg:setattr(self,'ready',bool(msg.data)),qos)

    def on_stall_command(self,msg):
        self.nav_request=(msg.linear.x,msg.linear.y,msg.angular.z);self.nav_request_stamp=self.now()

    def on_escape_costmap(self,msg):
        try:self.escape_costmap=EscapeCostmap(msg)
        except (ValueError,TypeError):self.escape_costmap=None

    def escape_costmap_problem(self):
        surface=getattr(self,'escape_costmap',None)
        return ('escape_costmap_missing' if surface is None else
                'escape_costmap_not_fresh' if not -.05<=self.now()-surface.stamp<=1. else None)

    def observe_confirmed_stall(self,monitor,target,pose):
        now=self.now();distance=math.dist(pose[:2],(target.pose.position.x,target.pose.position.y)) if pose else 0.
        yaw_error=abs(wrap(yaw(target.pose.orientation)-pose[2])) if pose else 0.
        if not self.ready or (distance<=.2 and yaw_error<=.2):
            self.stall_evidence={'confirmed':False,'stamp_sim_s':now,'reason':'not_ready_or_goal_pose_reached'}
            return monitor.observe(now,pose,False,False)
        if not 0<=now-self.stall_scene_stamp<=.2:
            scene,why=self.detour_scene();self.stall_scene_stamp=now
            self.stall_scene_result=(scene,why)
        scene,why=self.stall_scene_result
        healthy=scene is not None and self.escape_costmap_problem() is None
        near=False;room=None;centre_cost=None
        if healthy:
            _,room=clearance_features(scene,scene['pose'],(0.,0.));near=room<=.12
            tx,ty,angle=scene['map_from_odom'];c,s=math.cos(angle),math.sin(angle);ox,oy=scene['pose'][:2]
            centre_cost=self.escape_costmap.at_map((tx+c*ox-s*oy,ty+s*ox+c*oy),scene)
        high_cost=centre_cost is not None and centre_cost>=10
        monitor_stop=-.05<=now-getattr(self,'egress_block_stamp',-1.)<=.35
        requested=(self.nav_request is not None and -.05<=now-self.nav_request_stamp<=.35
            and (math.hypot(*self.nav_request[:2])>=.02 or abs(self.nav_request[2])>=.08))
        confirmed=monitor.observe(now,pose,requested or near or high_cost or monitor_stop,
                                  requested or near or high_cost or monitor_stop,healthy)
        self.stall_evidence={'confirmed':confirmed,'stamp_sim_s':now,'near_obstacle':near,
            'body_clearance_m':room,'monitor_stop_recent':monitor_stop,'requested_motion':bool(requested),
            'high_cost_region':high_cost,'centre_cost':centre_cost,
            'scene_ready':healthy,'scene_reason':why,'costmap_reason':self.escape_costmap_problem(),
            'costmap_age_sim_s':None if self.escape_costmap is None else now-self.escape_costmap.stamp}
        if confirmed:self.confirmed_stall=True
        return confirmed

    def consume_stall(self):
        self.confirmed_stall=False
        self.stall_evidence={**getattr(self,'stall_evidence',{}),'confirmed':False,'consumed':True}
