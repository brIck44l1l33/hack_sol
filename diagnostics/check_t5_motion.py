#!/usr/bin/env python3
"""Read-only WSL probe for T5 commands, collision inputs and actual motion."""
from pathlib import Path
import hashlib
import argparse
import json
import re
import subprocess
import sys
import time

PROBE=r'''
import json,time,math
from collections import Counter, deque
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy,qos_profile_sensor_data
from tf2_ros import Buffer, TransformListener, TransformException
from geometry_msgs.msg import Twist,PolygonStamped
from std_msgs.msg import String,Bool
from sensor_msgs.msg import Imu,LaserScan,PointCloud2,JointState
from nav_msgs.msg import Odometry,Path as NavPath
from rosgraph_msgs.msg import Clock
from rcl_interfaces.msg import Log
rclpy.init();node=Node("t5_motion_diagnostics")
data={"probe_version":23,"velocities":{},"status":{},"flags":{},"sensor_age_sim_s":{},"motion":{},"trajectories":{}}
metrics=RunMetrics()
path_history=PathHistory()
local_path_history=PathHistory()
narrow_path_history=PathHistory()
data['collision_monitor_events']=[]
def on_monitor_log(msg):
    if 'collision' not in msg.name.lower():return
    events=data['collision_monitor_events']
    value={'name':msg.name,'level':int(msg.level),'message':msg.msg[:500]}
    if events and all(events[-1][k]==v for k,v in value.items()):
        events[-1]['repeats']+=1;return
    events.append({**value,'repeats':1})
    if len(events)>40:events.pop(0)
subs_monitor_log=node.create_subscription(Log,'/rosout',on_monitor_log,10)
clock=[None];clock_bounds=[];stamps={};subs=[];arrivals={};joint_bounds={};gate_first=None;gate_last=None
mode_counts=Counter()
mission_events=[]
velocity_sums={}
motion_paths={}
latest_inputs={}
zone_polygon=None
zone_samples=deque()
last_zone_sample=-float('inf')
tf_buffer=Buffer()
tf_listener=TransformListener(tf_buffer,node)
def on_plan(msg,history=path_history):
    robot=None
    try:
        tf=tf_buffer.lookup_transform(msg.header.frame_id,'trunk',Time())
        stamp=tf.header.stamp.sec+tf.header.stamp.nanosec*1e-9
        if clock[0] is not None and -.05<=clock[0]-stamp<=.5:
            p=tf.transform.translation;q=tf.transform.rotation
            robot=(p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))
    except TransformException:pass
    points=[]
    for i in sample_indices(len(msg.poses)):
        p=msg.poses[i].pose.position;q=msg.poses[i].pose.orientation
        points.append((p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))))
    history.receive(msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9,msg.header.frame_id,
                         points,robot,len(msg.poses))
subs.append(node.create_subscription(NavPath,'/t5_nav/plan',on_plan,10))
subs.append(node.create_subscription(NavPath,'/t5/local_detour_path',lambda msg:on_plan(msg,local_path_history),10))
subs.append(node.create_subscription(NavPath,'/t5/narrow_path',lambda msg:on_plan(msg,narrow_path_history),10))
zone={
    'note':'Estimate from the probe DDS samples at checked-zero events, not the monitor internal buffer',
    'events':0,
    'scan':{'samples':0,'with_hits':0,'max_hits':0,'example_trunk_xyz':[]},
    'scan_filtered':{'samples':0,'with_hits':0,'max_hits':0,'example_trunk_xyz':[]},
    'depth':{'samples':0,'with_hits':0,'max_hits':0,'example_trunk_xyz':[]},
}

def sample_zone(wall):
    global last_zone_sample
    if clock[0] is None or wall-last_zone_sample < .25:
        return
    last_zone_sample=wall
    zone['events']+=1
    zone_samples.append((Time(seconds=clock[0]),wall,dict(latest_inputs)))


def points_in_zone(source,msg,target):
    if zone_polygon is None:return None
    stamp=Time.from_msg(msg.header.stamp)
    age=(target.nanoseconds-stamp.nanoseconds)*1e-9
    if not -.05<=age<=.5:
        return None
    tf=tf_buffer.lookup_transform_full('trunk',target,msg.header.frame_id,stamp,'odom')
    if source in ('scan','scan_filtered'):
        ranges=np.asarray(msg.ranges)
        angles=msg.angle_min+msg.angle_increment*np.arange(ranges.size)
        valid=np.isfinite(ranges)&(ranges>=msg.range_min)&(ranges<=msg.range_max)
        points=np.c_[ranges[valid]*np.cos(angles[valid]),ranges[valid]*np.sin(angles[valid]),np.zeros(valid.sum())]
    else:
        if msg.point_step!=12 or msg.height!=1 or msg.row_step!=len(msg.data):
            return None
        points=np.frombuffer(msg.data,dtype='>f4' if msg.is_bigendian else '<f4').reshape(-1,3)
    q=tf.transform.rotation
    xyz=np.array([q.x,q.y,q.z]);translation=tf.transform.translation
    cross=2*np.cross(xyz,points)
    points=points+q.w*cross+np.cross(xyz,cross)+[translation.x,translation.y,translation.z]
    edges=np.roll(zone_polygon,-1,axis=0)-zone_polygon
    relative=points[:,:2,None]-zone_polygon.T[None,:,:]
    cross=edges[:,0][None,:]*relative[:,1,:]-edges[:,1][None,:]*relative[:,0,:]
    mask=np.all(cross>=-1e-9,axis=1)|np.all(cross<=1e-9,axis=1)
    if source=='depth':
        mask&=(points[:,2]>=-.6)&(points[:,2]<=1.)
    return points[mask]


def inspect_pending_zones():
    for sample in list(zone_samples):
        target,wall,inputs=sample
        for source,msg in list(inputs.items()):
            try:
                hits=points_in_zone(source,msg,target)
            except TransformException:
                continue
            del inputs[source]
            if hits is None:
                continue
            entry=zone[source]
            entry['samples']+=1
            if len(hits):
                entry['with_hits']+=1
                if len(hits)>entry['max_hits']:
                    entry['max_hits']=len(hits)
                    entry['example_trunk_xyz']=hits[:5].round(3).tolist()
        if not inputs or time.monotonic()-wall>1.:
            zone_samples.remove(sample)

def on_zone(msg):
    global zone_polygon
    if msg.header.frame_id!='trunk' or len(msg.polygon.points)<3:return
    polygon=np.array([(p.x,p.y) for p in msg.polygon.points])
    if np.isfinite(polygon).all():zone_polygon=polygon
subs.append(node.create_subscription(PolygonStamped,"/t5/stop_zone",on_zone,10))

for topic in ("/t5/cmd_nav","/t5/cmd_smoothed","/t5/cmd_checked","/t5/cmd_narrow_checked","/cmd_vel","/cmd_vel_gated"):
    data["velocities"][topic]={"messages":0,"nonzero_messages":0,"last":None,"max_abs_vx":0.,"max_abs_vy":0.,"max_abs_wz":0.,"max_wall_gap_s":0.,
        "min_vx":None,"max_vx":None,"forward_messages":0,"reverse_messages":0}
    def capture(msg,topic=topic):
        wall=time.monotonic();s=data["velocities"][topic];s["messages"]+=1
        if topic in arrivals:s["max_wall_gap_s"]=max(s["max_wall_gap_s"],wall-arrivals[topic])
        arrivals[topic]=wall
        s["last"]=[round(msg.linear.x,5),round(msg.linear.y,5),round(msg.angular.z,5)]
        nonzero=max(abs(msg.linear.x),abs(msg.linear.y),abs(msg.angular.z))>1e-4
        if nonzero:s["nonzero_messages"]+=1
        sums=velocity_sums.setdefault(topic,[0.,0.])
        sums[0]+=abs(msg.linear.x);sums[1]+=math.hypot(msg.linear.x,msg.linear.y)
        vx=msg.linear.x
        s['min_vx']=vx if s['min_vx'] is None else min(s['min_vx'],vx)
        s['max_vx']=vx if s['max_vx'] is None else max(s['max_vx'],vx)
        if vx>1e-4:s['forward_messages']+=1
        if vx< -1e-4:s['reverse_messages']+=1
        if topic=='/t5/cmd_checked' and not nonzero:
            smoothed=data['velocities']['/t5/cmd_smoothed']['last']
            if smoothed and max(map(abs,smoothed))>1e-4 and wall-arrivals.get('/t5/cmd_smoothed',0.)<=.25:
                sample_zone(wall)
        s["max_abs_vy"]=max(s["max_abs_vy"],abs(msg.linear.y));s["max_abs_vx"]=max(s["max_abs_vx"],abs(msg.linear.x));s["max_abs_wz"]=max(s["max_abs_wz"],abs(msg.angular.z))
    subs.append(node.create_subscription(Twist,topic,capture,10))
for topic in ("/t5/command_status","/t5/perception_status","/t5/mission_status","/t5/motion_mode"):
    def on_status(msg,topic=topic):
        data['status'][topic]=msg.data
        if topic=='/t5/mission_status':
            try:metrics.status(json.loads(msg.data),clock[0])
            except (ValueError,TypeError):pass
        if topic=='/t5/motion_mode':mode_counts[msg.data]+=1
        if topic=='/t5/mission_status':
            try:
                value=json.loads(msg.data)
                details={k:value.get(k) for k in ('state','reason','direction','target','recovery_count','recovery_consecutive','phase','heading_rad','shift_m','angle_rad','attempt','attempt_limit','recovery_episode_attempts','progress_m','partial','soft_costs_ignored','frontier','new_unknown_boundary_m','new_unknown_fraction','goal_progress_m','backtracking','selection_reason','target_yaw_rad','target_body_xy_m','goal_precheck','low_information','attempts_preserved','distance_m','speed_limit_mps','route_turn_rad','route_tightness_m','predicted_route_coverage','exploration_guidance','recovery_selection','preferred_approach_yaw','heading_preference','search','front_facing','rejections','route_age_sim_s','scene_tf','recovery_audit','success','stall_evidence','recovery_policy','retry_same_target','frontier_search','retry_in_sim_s','route_retrace_m','route_retrace_tier','information_preference_only','narrow_passage','path_alignment')}
                if not mission_events or mission_events[-1]['details']!=details:
                    mission_events.append({'stamp_sim_s':clock[0],'details':details})
                    if len(mission_events)>200:mission_events.pop(0)
            except (ValueError,AttributeError,TypeError):pass
    subs.append(node.create_subscription(String,topic,on_status,10))
def on_detail(msg,topic):
    global gate_first,gate_last
    try:value=json.loads(msg.data)
    except (ValueError,TypeError):return
    data.setdefault("diagnostics",{})[topic]=value
    if topic=="/t5/command_diagnostics":
        counts=value.get("tick_counts",{})
        if gate_first is None:gate_first=dict(counts)
        gate_last=dict(counts)
for topic in ("/t5/command_diagnostics","/t5/perception_diagnostics","/t5/perception_health","/t5/scan_filter_status","/t5/recovery_clearance","/t5/escape_request","/t5/escape_status"):
    subs.append(node.create_subscription(String,topic,lambda m,t=topic:on_detail(m,t),10))
qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
subs.append(node.create_subscription(Bool,"/go1_ready",lambda m:data["flags"].__setitem__("ready",m.data),qos))
subs.append(node.create_subscription(Bool,"/t5/mission_active",lambda m:data["flags"].__setitem__("mission_active",m.data),10))
def on_clock(msg):
    t=msg.clock.sec+msg.clock.nanosec*1e-9;clock[0]=t;metrics.clock(t);sample=(time.monotonic(),t)
    if not clock_bounds:clock_bounds.extend([sample,sample])
    else:clock_bounds[-1]=sample
subs.append(node.create_subscription(Clock,"/clock",on_clock,qos_profile_sensor_data))
last_clearance_wall=-float('inf')
def sample_clearance(msg):
    global last_clearance_wall
    wall=time.monotonic()
    if wall-last_clearance_wall<.2 or zone_polygon is None:return
    last_clearance_wall=wall
    if clock[0] is None or not -.05<=clock[0]-(msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9)<=.5:return
    try:
        tf=tf_buffer.lookup_transform('trunk',msg.header.frame_id,Time.from_msg(msg.header.stamp))
        ranges=np.asarray(msg.ranges);angles=msg.angle_min+msg.angle_increment*np.arange(ranges.size)
        good=np.isfinite(ranges)&(ranges>=msg.range_min)&(ranges<=msg.range_max)
        points=np.c_[ranges[good]*np.cos(angles[good]),ranges[good]*np.sin(angles[good]),np.zeros(good.sum())]
        if not len(points):return
        q=tf.transform.rotation;xyz=np.array([q.x,q.y,q.z]);v=tf.transform.translation
        cross=2*np.cross(xyz,points);points=points+q.w*cross+np.cross(xyz,cross)+[v.x,v.y,v.z]
        low=zone_polygon.min(axis=0);high=zone_polygon.max(axis=0)
        # StopZone is a trunk-aligned rectangle in both released profiles.
        offsets=np.maximum(np.maximum(low-points[:,:2],points[:,:2]-high),0.)
        metrics.clearance(float(np.min(np.linalg.norm(offsets,axis=1))))
    except (TransformException,ValueError):pass
try:
    from gazebo_msgs.msg import ContactsState
    for foot in ('FL','FR','RL','RR'):
        topic='/go1_contacts/'+foot
        def contacts(msg,topic=topic):
            metrics.contacts(topic,[(n.x,n.y,n.z) for state in msg.states for n in state.contact_normals])
        subs.append(node.create_subscription(ContactsState,topic,contacts,qos_profile_sensor_data))
except ImportError:
    data['contact_reader_in_console']='gazebo_msgs unavailable; --contacts starts a separate passive reader from the existing Simulator image'

for topic,kind in (("/odom",Odometry),("/scan",LaserScan),("/t5/scan_filtered",LaserScan),("/imu/data",Imu),("/t5/obstacles",PointCloud2),("/odom/ground_truth",Odometry)):
    def stamp(msg,topic=topic):
        t=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9;stamps[topic]=t
        if topic=='/scan':
            latest_inputs['scan']=msg
            sample_clearance(msg)
        if topic=='/t5/scan_filtered':latest_inputs['scan_filtered']=msg
        if topic=='/t5/obstacles':latest_inputs['depth']=msg
        if topic in ("/odom","/odom/ground_truth"):
            p=msg.pose.pose.position;sample=[t,p.x,p.y,p.z]
            if topic=='/odom/ground_truth':
                q=msg.pose.pose.orientation
                metrics.motion(t,p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))
            if not all(math.isfinite(x) for x in sample):return
            if topic not in data["motion"]:
                data["motion"][topic]={"first":sample,"last":sample,"messages":0}
                motion_paths[topic]=0.
            else:
                previous=data["motion"][topic]["last"]
                if sample[0]<=previous[0]:return
                motion_paths[topic]+=math.hypot(sample[1]-previous[1],sample[2]-previous[2])
            data["motion"][topic]["last"]=sample;data["motion"][topic]["messages"]+=1
        if topic=="/imu/data":
            q=msg.orientation;n=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w
            data["flags"]["imu_up_cos"]=(1-2*(q.x*q.x+q.y*q.y)/n) if n>1e-8 else None
        if topic=="/t5/obstacles":data["flags"]["obstacle_points"]=int(msg.width*msg.height)
    subs.append(node.create_subscription(kind,topic,stamp,qos_profile_sensor_data))
def joints(msg):
    for name,value in zip(msg.name,msg.position):
        if not math.isfinite(value):continue
        old=joint_bounds.get(name,[value,value]);joint_bounds[name]=[min(old[0],value),max(old[1],value)]
subs.append(node.create_subscription(JointState,"/joint_states",joints,qos_profile_sensor_data))
try:
    from trajectory_msgs.msg import JointTrajectory
    for topic in ("/champ/joint_trajectory","/joint_group_effort_controller/joint_trajectory"):
        data["trajectories"][topic]={"messages":0,"max_command_range_rad":0.};bounds={}
        def trajectory(msg,topic=topic,bounds=bounds):
            entry=data["trajectories"][topic];entry["messages"]+=1
            for point in msg.points:
                for name,value in zip(msg.joint_names,point.positions):
                    if not math.isfinite(value):continue
                    old=bounds.get(name,[value,value]);bounds[name]=[min(old[0],value),max(old[1],value)]
            entry["max_command_range_rad"]=max((b-a for a,b in bounds.values()),default=0.)
        subs.append(node.create_subscription(JointTrajectory,topic,trajectory,qos_profile_sensor_data))
except ImportError:data["trajectories"]["note"]="trajectory_msgs unavailable in console; joint_states still observed"
tf_samples=[]
last_tf_sample=-float('inf')
def sample_tf_times(wall):
    global last_tf_sample
    if clock[0] is None or wall-last_tf_sample<.25:return
    last_tf_sample=wall;entry={'now_sim_s':clock[0]}
    def seconds(tf):return tf.header.stamp.sec+tf.header.stamp.nanosec*1e-9
    try:
        latest=tf_buffer.lookup_transform('map','odom',Time())
        entry['latest_map_odom_age_sim_s']=clock[0]-seconds(latest)
        body=tf_buffer.lookup_transform('odom','trunk',Time())
        entry['body_stamp_sim_s']=seconds(body)
        entry['body_age_sim_s']=clock[0]-seconds(body)
        aligned=tf_buffer.lookup_transform('map','odom',Time.from_msg(body.header.stamp))
        entry['aligned_map_odom_stamp_sim_s']=seconds(aligned)
        entry['query_at_body_stamp_available']=True
    except TransformException as error:
        entry['query_at_body_stamp_available']=False;entry['error']=str(error)[:300]
    tf_samples.append(entry)
    if len(tf_samples)>60:tf_samples.pop(0)
end=time.monotonic()+OBSERVATION_SECONDS
while time.monotonic()<end:
    rclpy.spin_once(node,timeout_sec=.05)
    inspect_pending_zones()
    sample_tf_times(time.monotonic())
    if STOP_AT_TERMINAL and metrics.terminal is not None:break
for topic,stats in data['velocities'].items():
    count=stats['messages'];sums=velocity_sums.get(topic,[0.,0.])
    stats['mean_abs_vx']=round(sums[0]/count,6) if count else None
    stats['mean_planar_command_speed']=round(sums[1]/count,6) if count else None
data['velocity_mean_note']='Sample averages, including zeros; not a synchronized input/output transfer ratio'
data['motion_modes_observed']=dict(mode_counts)
data['mission_events']=mission_events
data['stop_zone_estimate']=zone
zone['polygon_trunk_xy_m']=zone_polygon.tolist() if zone_polygon is not None else None
zone['geometry_source']='/t5/stop_zone' if zone_polygon is not None else 'unavailable; no hit counts inferred'
if gate_last is not None:
    data["command_gate_tick_delta"]={k:v-gate_first.get(k,0) for k,v in gate_last.items()}
else:data["diagnostics_note"]="No motion diagnostics received; check running Participant version"
if clock_bounds:
    first,last=clock_bounds;wall=last[0]-first[0];sim=last[1]-first[1]
    data["clock_progress"]={"wall_seconds":round(wall,4),"sim_seconds":round(sim,4),"real_time_factor":round(sim/wall,5) if wall>0 else None}
for topic in ("/odom","/scan","/t5/scan_filtered","/imu/data","/t5/obstacles"):
    data["sensor_age_sim_s"][topic]=round(clock[0]-stamps[topic],4) if clock[0] is not None and topic in stamps else None
for topic,entry in data["motion"].items():
    entry["displacement_m"]=round(math.dist(entry["first"][1:],entry["last"][1:]),6)
    elapsed=entry["last"][0]-entry["first"][0]
    entry["sim_seconds"]=round(elapsed,4)
    entry["path_xy_m"]=round(motion_paths.get(topic,0.),6)
    entry["mean_planar_speed_mps"]=round(motion_paths.get(topic,0.)/elapsed,6) if elapsed>0 else None
data["joint_motion"]={"observed_joints":len(joint_bounds),"max_joint_range_rad":max((b-a for a,b in joint_bounds.values()),default=None)}
for topic in ("/cmd_vel","/cmd_vel_gated"):
    data[topic+"_subscribers"]=[x.node_namespace.rstrip("/")+"/"+x.node_name for x in node.get_subscriptions_info_by_topic(topic)]
    data[topic+"_publishers"]=[x.node_namespace.rstrip("/")+"/"+x.node_name for x in node.get_publishers_info_by_topic(topic)]
data["ready_publishers"]=[{"node":p.node_namespace.rstrip("/")+"/"+p.node_name,"durability":str(p.qos_profile.durability)} for p in node.get_publishers_info_by_topic("/go1_ready")]
data['run_metrics']=metrics.result()
data['planned_paths']=path_history.result()
data['local_detour_paths']=local_path_history.result()
data['narrow_paths']=narrow_path_history.result()
data['tf_time_samples']=tf_samples
print(json.dumps(data,ensure_ascii=False,indent=2))
node.destroy_node();node.context.try_shutdown()
'''


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--console')
    parser.add_argument('--participant',help='Match the console and logs to this running Participant')
    parser.add_argument('--seconds',type=float,default=8.)
    parser.add_argument('--output',type=Path,help='Save structured report on the WSL host')
    parser.add_argument('--until-terminal',action='store_true',help='Record until mission ends or --seconds expires')
    parser.add_argument('--contacts',action='store_true',help='Read named foot contacts in a temporary external container using the already installed Simulator image')
    args=parser.parse_args()
    if not 3<=args.seconds<=14400:parser.error('--seconds must be 3..14400 wall seconds')
    contact_observer=None;contact_error=None
    try:
        def inspect(container):
            return json.loads(subprocess.check_output(['docker','inspect','--type','container',container],text=True))[0]

        participant_id=inspect(args.participant)['Id'] if args.participant else None
        name=args.console
        if not name:
            filters=['--filter','label=go1.t5console.project=go1-t5-console']
            if participant_id:
                filters+=['--filter','label=go1.t5console.participant='+participant_id]
            names=subprocess.check_output(['docker','ps','-q',*filters],text=True).split()
            if len(names)!=1:parser.error('Start one T5 console, or pass --console NAME')
            name=names[0]
        labels=inspect(name)['Config'].get('Labels') or {}
        linked_participant=labels.get('go1.t5console.participant')
        if participant_id and linked_participant!=participant_id:
            parser.error('The console is linked to a different Participant')
        if linked_participant:
            target=inspect(linked_participant)
            print('Participant:',target['Name'].lstrip('/'),'image:',target['Image'],flush=True)
        if args.contacts:
            try:
                if not linked_participant:raise ValueError('Contact reader requires a console linked to Participant')
                from contact_observer import ContactObserver
                sim=inspect(target['Name'].lstrip('/').rsplit('-',1)[0]+'-sim')
                contact_observer=ContactObserver(inspect(name),sim,args.seconds)
            except (OSError,ValueError,KeyError,subprocess.SubprocessError) as error:
                contact_error={'state':'reader_start_failed','error':str(error)}
        started=int(time.time())-1
        code=(Path(__file__).with_name('run_metrics.py').read_text()+'\n'+Path(__file__).with_name('path_history.py').read_text()+'\n'+PROBE).replace('OBSERVATION_SECONDS',repr(args.seconds)).replace('STOP_AT_TERMINAL',repr(args.until_terminal))
        result=subprocess.run(['docker','exec','-i','--user','ros',name,'bash','-c',
            'source /opt/ros/humble/setup.bash; exec python3 -'],input=code,text=True,stdout=subprocess.PIPE)
        print(result.stdout,flush=True)
        if result.returncode:return result.returncode
        report=json.loads(result.stdout)
        if args.contacts:
            report['external_foot_contacts']=contact_observer.finish() if contact_observer is not None else contact_error
            contact_summary={k:v for k,v in report['external_foot_contacts'].items() if k not in ('other_or_unclassified_contact_events',)}
            print('External foot contacts:',json.dumps(contact_summary,ensure_ascii=False),flush=True)
        report['configuration_hashes']={}
        if linked_participant:
            report['participant']={'name':target['Name'],'image':target['Image']}
            for filename in ('nav2.yaml','mission.yaml','go1_omni_lattice.json'):
                content=subprocess.run(['docker','exec','--user','ros',linked_participant,'cat',
                    '/opt/solution/install/share/go1_navigation/config/'+filename],stdout=subprocess.PIPE,stderr=subprocess.PIPE)
                if content.returncode==0:report['configuration_hashes'][filename]=hashlib.sha256(content.stdout).hexdigest()
            try:
                sim=inspect(target['Name'].lstrip('/').rsplit('-',1)[0]+'-sim')
                report['simulator_image']=sim['Image']
            except subprocess.SubprocessError:pass
        if args.output:
            args.output.parent.mkdir(parents=True,exist_ok=True)
            args.output.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
            print('Report saved:',args.output.resolve(),flush=True)
        if linked_participant:
            logs=subprocess.run(['docker','logs','--since',str(started),linked_participant],
                                stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
            lines=[line for line in logs.stdout.splitlines()
                   if re.search(r'polygon|collision_monitor|no valid trajectories|failed to make progress|command gate|recovery|no reachable|frontier|rotation shim|rotating to heading',line,re.I)]
            print('\nParticipant logs from the observation interval:')
            print('\n'.join(lines[-45:]) or '(no matching lines)')
        return 0
    except (OSError,subprocess.SubprocessError,ValueError) as e:
        print('Diagnostics failed: '+str(e),file=sys.stderr);return 1
    finally:
        if contact_observer is not None:contact_observer.close()


if __name__=='__main__':raise SystemExit(main())
