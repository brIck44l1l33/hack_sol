"""Independent live scene checks for a short receding-only recovery lease."""
import json
import math
import numpy as np
from .geometry import yaw,rotation,wrap
from .policy import CAMERAS,camera_problems
from .egress_geometry import prove_egress
from .scene_tf import aligned_transforms
from .lidar_health import scan_problem


class Raster:
    def __init__(self,msg):
        self.res=float(msg.info.resolution)
        if not .01<=self.res<=.2:raise ValueError('unsupported_map_resolution')
        self.grid=np.asarray(msg.data,dtype=np.int16).reshape(msg.info.height,msg.info.width)
        self.origin=(msg.info.origin.position.x,msg.info.origin.position.y)
        angle=yaw(msg.info.origin.orientation);self.c=math.cos(angle);self.s=math.sin(angle)
    def cell(self,xy):
        x,y=xy[0]-self.origin[0],xy[1]-self.origin[1]
        return math.floor((-self.s*x+self.c*y)/self.res),math.floor((self.c*x+self.s*y)/self.res)


def live_scene(owner):
    """No absent packet is interpreted as empty/free space."""
    from tf2_ros import TransformException
    now=owner.get_clock().now().nanoseconds*1e-9
    problem=owner.recovery_inputs_problem()
    if problem:return None,problem
    if owner.map is None or not -.05<=now-owner.map_stamp<=5.:return None,'map_not_fresh'
    use_depth=getattr(owner,'use_depth_obstacles',False)
    if use_depth:
        problems=camera_problems(now,owner.camera_stamps,CAMERAS)
        if problems:return None,'camera:'+','.join(problems)
        fractions=getattr(owner,'camera_depth_fraction',{})
        if not all(isinstance(fractions.get(n),(int,float)) and math.isfinite(fractions[n]) and .05<=fractions[n]<=1. for n in CAMERAS):
            return None,'depth_coverage_unproven'
    try:
        body,h,reason=aligned_transforms(owner,now)
        if body is None:return None,reason
        tr=h.transform.translation;map_from_odom=(tr.x,tr.y,yaw(h.transform.rotation))
        tr=body.transform.translation
        p=(tr.x,tr.y,yaw(body.transform.rotation))
        depth=np.empty((0,2))
        if use_depth:
            points=np.asarray(owner.escape_depth)
            local=(points-[tr.x,tr.y,tr.z])@rotation(body.transform.rotation)
            height=(local[:,2]>=-.6)&(local[:,2]<=1.)
            depth=points[height,:2]
    except TransformException:return None,'scene_tf_pending'
    scan=owner.escape_scan;ranges=np.asarray(scan.ranges)
    problem=scan_problem(scan)
    if problem:return None,problem
    valid=np.isfinite(ranges)&(ranges>=scan.range_min)&(ranges<=scan.range_max)
    angles=scan.yaw+scan.angle_min+scan.angle_increment*np.flatnonzero(valid)
    hits=np.c_[scan.xy[0]+ranges[valid]*np.cos(angles),scan.xy[1]+ranges[valid]*np.sin(angles)]
    points=np.concatenate((hits,depth),axis=0)
    key=id(owner.map)
    if getattr(owner,'egress_raster_key',None)!=key:
        try:owner.egress_raster=Raster(owner.map)
        except (ValueError,TypeError):return None,'invalid_map'
        owner.egress_raster_key=key
    half=(owner.recovery_half_length,owner.recovery_half_width)
    return {'pose':p,'points':points,'grid':owner.egress_raster,'map_from_odom':map_from_odom,'half':half},'ready'


def check_scene(scene,origin,delta,authorized=None,require_overlap=True,lateral_release=False):
    return prove_egress(scene['points'],scene['grid'],origin,scene['pose'],delta,scene['half'],
                        scene['map_from_odom'],authorized=authorized,require_overlap=require_overlap,lateral_release=lateral_release)


class EgressGuard:
    def init_egress_guard(self):
        from pathlib import Path
        import yaml
        from ament_index_python.packages import get_package_share_directory
        from tf2_ros import Buffer,TransformListener
        from rclpy.duration import Duration
        from sensor_msgs.msg import LaserScan
        from nav_msgs.msg import OccupancyGrid
        from std_msgs.msg import String
        from rclpy.qos import qos_profile_sensor_data
        from .route_geometry import effective_body_size
        self.egress_enabled=bool(self.declare_parameter('egress_enabled',True).value)
        if not self.egress_enabled:return
        self.unchecked_reverse_on_stall=bool(self.declare_parameter('unchecked_reverse_on_stall',False).value)
        self.unchecked_reverse_use_history=bool(self.declare_parameter('unchecked_reverse_use_history',True).value)
        from .retreat_trail import RetreatTrail
        self.retreat_trail=RetreatTrail();self.latest_odom_pose=None;self.exit_history=False
        self.exit_unchecked=False
        self.allow_geometry_retreat=bool(self.declare_parameter('allow_geometry_retreat',True).value)
        self.buffer=Buffer(cache_time=Duration(seconds=5.));self.egress_listener=TransformListener(self.buffer,self)
        self.init_recovery_inputs();self.map=None;self.map_stamp=-1.;self.map_generation=0
        self.camera_depth_fraction={}
        root=Path(get_package_share_directory('go1_navigation'))/'config'
        nav=yaml.safe_load((root/'nav2.yaml').read_text())['t5_nav']
        mission=yaml.safe_load((root/'mission.yaml').read_text())['go1_t5_mission']['ros__parameters']
        self.recovery_half_length,self.recovery_half_width=effective_body_size(nav,
            float(mission['recovery_half_length_m']),float(mission['recovery_half_width_m']))
        self.exit_request=None;self.exit_received=-1.;self.exit_active_id=None;self.exit_origin=None
        self.exit_authorized=None;self.exit_started=-1.;self.exit_diag_id=None;self.exit_mode_start=-1.
        self.exit_result={};self.egress_raster_key=None;self.exit_request_seq=-1;self.exit_used_ids=set();self.last_native_stop=-1.;self.exit_idle_status_wall=-1.
        self.exit_status_pub=self.create_publisher(String,'/t5/escape_status',10)
        self.create_subscription(String,'/t5/escape_request',self.on_exit_request,10)
        self.create_subscription(LaserScan,'/t5/scan_filtered',self.on_escape_scan,qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid,'/map',self.on_exit_map,1)

    def on_exit_map(self,msg):
        if msg.header.frame_id=='map' and msg.info.width*msg.info.height==len(msg.data):
            self.map=msg;self.map_stamp=self.get_clock().now().nanoseconds*1e-9;self.map_generation+=1

    def pose(self,frame='map'):
        from rclpy.time import Time
        from tf2_ros import TransformException
        try:
            tf=self.buffer.lookup_transform(frame,'trunk',Time());t=tf.header.stamp.sec+tf.header.stamp.nanosec*1e-9
            if not -.05<=self.get_clock().now().nanoseconds*1e-9-t<=.5:return None
            p=tf.transform.translation;return (p.x,p.y,yaw(tf.transform.rotation))
        except TransformException:return None

    def reset_exit_mode(self,now,entering=False):
        if not entering and getattr(self,'exit_history',False) and self.exit_active_id is not None:
            if getattr(self,'latest_odom_pose',None) is None or not -.05<=now-self.odom<=.25:
                self.retreat_trail.clear()
            else:self.retreat_trail.rewind(self.latest_odom_pose,self.exit_history_index,len(self.exit_history_path))
        if self.exit_active_id is not None:self.exit_used_ids.add(self.exit_active_id)
        self.exit_request=None;self.exit_received=-1.;self.exit_active_id=None
        self.exit_origin=None;self.exit_authorized=None;self.exit_started=-1.;self.exit_unchecked=False;self.exit_history=False
        self.exit_mode_start=now if entering else -1.

    def on_exit_request(self,msg):
        self.exit_request=None;self.exit_received=-1.
        try:
            value=json.loads(msg.data)
            if not isinstance(value.get('lease_id'),str) or len(value['lease_id'])!=32:return
            if type(value.get('sequence')) is not int or value['sequence']<0:return
            self.exit_diag_id=value['lease_id'];self.exit_request_seq=value['sequence']
            if value.get('active') is not True:return
            stamp=value['stamp_sim_s'];origin=value['origin'];delta=value['delta']
            if not isinstance(stamp,(int,float)) or len(origin)!=3 or len(delta)!=2:return
            if not all(isinstance(x,(int,float)) and math.isfinite(x) for x in (stamp,*origin,*delta)):return
            if not .025<=math.hypot(*delta)<=.100001 or delta[0]>0 or (abs(delta[0])>1e-9 and abs(delta[1])>1e-9):return
            if 'unchecked_reverse' in value and type(value['unchecked_reverse']) is not bool:return
            if value.get('unchecked_reverse',False) and (delta[0]>=0 or abs(delta[1])>1e-9 or value.get('lateral_release',False)):return
            if 'lateral_release' in value and type(value['lateral_release']) is not bool:return
            if value.get('lateral_release',False) and abs(delta[0])>1e-9:return
            self.exit_request=value;self.exit_received=float(stamp)
        except (ValueError,KeyError,TypeError):return

    def checked_exit(self,now):
        self.exit_result={'accepted':False,'reason':'exit_disabled','progress_m':0.}
        def stop(reason):
            self.exit_result['reason']=reason;return (0.,0.,0.),reason
        if not self.egress_enabled:return stop('exit_disabled')
        value=self.exit_request
        if value is None or not -.05<=now-self.exit_received<=.15:return stop('exit_request_missing_or_stale')
        if self.exit_mode_start<0 or not 0<=now-self.exit_mode_start<=4.:return stop('exit_mode_timeout')
        uid=value['lease_id']
        if uid in self.exit_used_ids:return stop('exit_lease_already_used')
        origin=tuple(value['origin']);delta=tuple(value['delta'])
        release=value.get('lateral_release',False)
        if self.exit_active_id is not None and uid!=self.exit_active_id:return stop('exit_lease_changed')
        unchecked=value.get('unchecked_reverse',False)
        if self.exit_active_id is not None and unchecked!=getattr(self,'exit_unchecked',False):return stop('exit_unchecked_mode_changed')
        if unchecked:
            if not getattr(self,'unchecked_reverse_on_stall',False):return stop('unchecked_reverse_disabled')
            if self.exit_active_id is None:
                self.exit_history=getattr(self,'unchecked_reverse_use_history',False)
                if self.exit_history:
                    if getattr(self,'latest_odom_pose',None) is None or not -.05<=now-self.odom<=.25:return stop('return_odom_not_fresh')
                    path=self.retreat_trail.reverse_path()
                    if path is None:return stop('return_history_missing')
                    self.exit_history_path=path;self.exit_history_index=0
                self.exit_active_id=uid;self.exit_origin=origin;self.exit_delta=delta
                self.exit_started=now;self.exit_unchecked=True
            elif origin!=self.exit_origin or delta!=self.exit_delta:return stop('exit_geometry_changed')
            elapsed=now-self.exit_started
            self.exit_result.update(progress_m=None,elapsed_sim_s=max(0.,elapsed),obstacle_checks=False)
            if elapsed<0:return stop('clock_reset')
            if elapsed>=2.-1e-9:return stop('unchecked_reverse_duration_reached')
            if self.exit_history:
                if getattr(self,'latest_odom_pose',None) is None or not -.05<=now-self.odom<=.25:return stop('return_odom_not_fresh')
                from .retreat_trail import retreat_velocity
                command,self.exit_history_index=retreat_velocity(self.exit_history_path,self.latest_odom_pose,self.exit_history_index)
                self.exit_result.update(return_mode='odom_trail',history_index=self.exit_history_index,history_points=len(self.exit_history_path))
            else:
                command=(-.10,0.,0.);self.exit_result['return_mode']='body_reverse'
            self.exit_result.update(accepted=True,reason='unchecked_reverse_active',elapsed_sim_s=elapsed)
            return command,None
        if (self.exit_active_id is None and not getattr(self,'allow_geometry_retreat',False)
            and (getattr(self,'last_native_stop',-1.)<0 or not -.05<=now-self.last_native_stop<=15.)):
            return stop('no_recent_monitor_stop')
        scene,reason=live_scene(self)
        if scene is None:return stop(reason)
        if self.exit_active_id is None:
            if math.dist(origin[:2],scene['pose'][:2])>.02 or abs(wrap(origin[2]-scene['pose'][2]))>.02:return stop('exit_origin_mismatch')
            ok,reason,authorized=check_scene(scene,origin,delta,require_overlap=not release,lateral_release=release)
            if not ok:return stop(reason)
            self.exit_active_id=uid;self.exit_origin=origin;self.exit_delta=delta;self.exit_authorized=authorized;self.exit_started=now
            self.exit_map_transform=scene['map_from_odom'];self.exit_half=scene['half']
            self.exit_lateral_release=release
        elif origin!=self.exit_origin or delta!=self.exit_delta:return stop('exit_geometry_changed')
        if release!=getattr(self,'exit_lateral_release',False):return stop('exit_release_mode_changed')
        if now-self.exit_started>4.:return stop('exit_lease_timeout')
        h=scene['map_from_odom'];old=self.exit_map_transform
        if math.dist(h[:2],old[:2])>.03 or abs(wrap(h[2]-old[2]))>.03 or scene['half']!=self.exit_half:return stop('exit_map_or_body_changed')
        ok,reason,_=check_scene(scene,origin,delta,self.exit_authorized,require_overlap=False,lateral_release=release)
        if not ok:return stop(reason)
        c,s=math.cos(origin[2]),math.sin(origin[2]);total=math.hypot(*delta)
        ux=(c*delta[0]-s*delta[1])/total;uy=(s*delta[0]+c*delta[1])/total
        p=scene['pose'];progress=(p[0]-origin[0])*ux+(p[1]-origin[1])*uy
        self.exit_result['progress_m']=progress
        if progress>=total-.005:return stop('exit_distance_reached')
        c,s=math.cos(p[2]),math.sin(p[2]);velocity=(.05*(c*ux+s*uy),.05*(-s*ux+c*uy),0.)
        self.exit_result.update(accepted=True,reason='receding_clearance_verified')
        return velocity,None

    def publish_exit_status(self,now,actual,reasons):
        from std_msgs.msg import String
        if self.exit_diag_id is None:
            import time
            wall=time.monotonic()
            if wall-getattr(self,'exit_idle_status_wall',-1.)<.2:return
            self.exit_idle_status_wall=wall
            self.exit_status_pub.publish(String(data=json.dumps({'lease_id':None,'stamp_sim_s':now,
                'native_stop_stamp_sim_s':getattr(self,'last_native_stop',-1.),'version':'0.1.43'})))
            return
        active=self.motion_mode=='recovery_exit'
        stopped=max(map(abs,actual))<1e-7
        terminal=stopped and (not active or bool(reasons) or not self.exit_result.get('accepted',False))
        self.exit_status_pub.publish(String(data=json.dumps({'lease_id':self.exit_diag_id,'stamp_sim_s':now,'request_seq':self.exit_request_seq,'native_stop_stamp_sim_s':getattr(self,'last_native_stop',-1.),
            **self.exit_result,'accepted':active and not reasons and self.exit_result.get('accepted',False),
            'output':list(actual),'terminal':terminal,'stopped':stopped,'version':'0.1.43'})))
