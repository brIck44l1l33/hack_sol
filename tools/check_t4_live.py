#!/usr/bin/env python3
"""LOCAL real-ROS T4 validation. Never launched by Participant entrypoint.
Reads public diagnostic GT ONLY for scoring. Publishes test motion separately
from the estimator. Run inside a fresh T4 participant container.
"""
import argparse
import json
import math
from pathlib import Path
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist,TwistWithCovarianceStamped,PoseWithCovarianceStamped,AccelWithCovarianceStamped
from sensor_msgs.msg import Imu
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Bool
from tf2_msgs.msg import TFMessage
from diagnostic_msgs.msg import DiagnosticArray
from t4_metrics import rpe,drift,rate,quat,diagnostic_level,trajectory_error,receipt_age,rates_by_phase,local_trial_pass
from t4_identity import read_identity
from t4_trajectory import motion_phases,acceleration_summary


def pose_row(stamp,p,q):
    return [stamp,p.x,p.y,p.z,q.x,q.y,q.z,q.w]


class Probe(Node):
    def __init__(self):
        super().__init__('local_t4_validation')
        self.clock=None;self.last_clock_wall=time.monotonic();self.ready=False
        self.odom=[];self.gt=[];self.tf=[];self.diagnostics=[];self.frame_errors=0;self.invalid=0;self.invalid_tf=0
        self.invalid_diagnostics=0;self.nonincreasing_odom=0;self.nonincreasing_tf=0
        self.inputs={key:[] for key in ('imu','legs','lidar','height','acceleration','acceleration_filtered')}
        self.input_receipts={key:[] for key in self.inputs}
        self.wall_start=time.monotonic()
        self.input_frames={};self.invalid_inputs=0
        self.command=self.create_publisher(Twist,'/cmd_vel',10)
        self.create_subscription(Clock,'/clock',self.on_clock,qos_profile_sensor_data)
        self.create_subscription(Odometry,'/odom',self.on_odom,100)
        self.create_subscription(Odometry,'/odom/ground_truth',self.on_gt,qos_profile_sensor_data)
        tf_qos=QoSProfile(depth=1000,reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(TFMessage,'/tf',self.on_tf,tf_qos)
        self.create_subscription(DiagnosticArray,'/diagnostics',self.on_diagnostics,10)
        self.create_subscription(Imu,'/t4/imu',self.capture_imu,100)
        self.create_subscription(TwistWithCovarianceStamped,'/t4/leg_twist',lambda m:self.capture_twist('legs',m),100)
        self.create_subscription(TwistWithCovarianceStamped,'/t4/lidar_twist',lambda m:self.capture_twist('lidar',m),100)
        self.create_subscription(PoseWithCovarianceStamped,'/t4/body_height',self.capture_height,100)
        self.create_subscription(AccelWithCovarianceStamped,'/t4/imu_accel',lambda m:self.capture_acceleration('acceleration',m),qos_profile_sensor_data)
        self.create_subscription(AccelWithCovarianceStamped,'/t4/imu_accel_filtered',lambda m:self.capture_acceleration('acceleration_filtered',m),qos_profile_sensor_data)
        qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool,'/go1_ready',lambda m:setattr(self,'ready',m.data),qos)
    def capture(self,key,header,values):
        t=header.stamp.sec+header.stamp.nanosec*1e-9
        row=[t,*values]
        if not np.isfinite(row).all():
            self.invalid_inputs+=1;return
        self.input_frames[key]=header.frame_id
        rows=self.inputs[key]
        if not rows or t>rows[-1][0]:
            rows.append(row)
            if self.clock is not None:
                self.input_receipts[key].append([t,self.clock,time.monotonic()-self.wall_start])
    def capture_imu(self,m):
        q=m.orientation;w=m.angular_velocity
        self.capture('imu',m.header,[q.x,q.y,q.z,q.w,w.x,w.y,w.z])
    def capture_twist(self,key,m):
        v=m.twist.twist.linear;w=m.twist.twist.angular;c=m.twist.covariance
        self.capture(key,m.header,[v.x,v.y,v.z,w.x,w.y,w.z,c[0],c[7],c[14]])
    def capture_acceleration(self,key,m):
        expected='trunk' if key=='acceleration' else 'odom'
        if m.header.frame_id!=expected:
            self.invalid_inputs+=1
            return
        v=m.accel.accel.linear;c=m.accel.covariance
        if any(not math.isfinite(c[i]) or c[i]<0 for i in (0,7,14)):
            self.invalid_inputs+=1
            return
        self.capture(key,m.header,[v.x,v.y,v.z,c[0],c[7],c[14]])
    def capture_height(self,m):
        self.capture('height',m.header,[m.pose.pose.position.z,m.pose.covariance[14]])
    def on_clock(self,m):
        t=m.clock.sec+m.clock.nanosec*1e-9
        if self.clock is not None and t<self.clock:
            raise RuntimeError('/clock reset; restart with a new container pair')
        self.clock=t;self.last_clock_wall=time.monotonic()
    def on_odom(self,m):
        t=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        row=pose_row(t,m.pose.pose.position,m.pose.pose.orientation)
        if m.header.frame_id!='odom' or m.child_frame_id!='trunk':self.frame_errors+=1
        twist=m.twist.twist
        numeric=[*row,twist.linear.x,twist.linear.y,twist.linear.z,
                 twist.angular.x,twist.angular.y,twist.angular.z,*m.pose.covariance,*m.twist.covariance]
        variances=[c[i] for c in (m.pose.covariance,m.twist.covariance) for i in (0,7,14,21,28,35)]
        if not np.isfinite(numeric).all() or min(variances)<0 or abs(np.linalg.norm(row[4:])-1)>1e-3:
            self.invalid+=1;return
        if not self.odom or row[0]>self.odom[-1][0]:self.odom.append(row)
        else:self.nonincreasing_odom+=1
    def on_gt(self,m):
        t=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        row=pose_row(t,m.pose.pose.position,m.pose.pose.orientation)
        if np.isfinite(row).all() and np.linalg.norm(row[4:])>.5 and (not self.gt or row[0]>self.gt[-1][0]):self.gt.append(row)
    def on_tf(self,m):
        for t in m.transforms:
            if t.header.frame_id=='odom' and t.child_frame_id=='trunk':
                stamp=t.header.stamp.sec+t.header.stamp.nanosec*1e-9
                row=pose_row(stamp,t.transform.translation,t.transform.rotation)
                if not np.isfinite(row).all() or abs(np.linalg.norm(row[4:])-1)>1e-3:
                    self.invalid_tf+=1;continue
                if not self.tf or row[0]>self.tf[-1][0]:self.tf.append(row)
                else:self.nonincreasing_tf+=1
    def on_diagnostics(self,m):
        for s in m.status:
            if s.name.startswith('go1_t4/'):
                try:
                    level=diagnostic_level(s.level)
                except (TypeError,ValueError):
                    self.invalid_diagnostics+=1
                    continue
                self.diagnostics.append([self.clock,s.name,level,s.message])
    def send(self,v=0.,w=0.):
        m=Twist();m.linear.x=float(v);m.angular.z=float(w);self.command.publish(m)
    def phase(self,name,seconds,v=0.,w=0.):
        start=self.clock;next_send=-1
        print(f'{name}: {seconds:.2f}s sim time; vx={v}, wz={w}',flush=True)
        while self.clock-start<seconds:
            rclpy.spin_once(self,timeout_sec=.05)
            if time.monotonic()-self.last_clock_wall>30:
                raise RuntimeError('No /clock for 30 seconds wall time')
            if self.clock>=next_send:
                self.send(v,w);next_send=self.clock+.1
        self.send()
        return start,self.clock


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--side-m',type=float,default=1.)
    parser.add_argument('--trajectory',choices=('square',),default='square')
    parser.add_argument('--output',default='/tmp/t4_live_report.json')
    parser.add_argument('--observe-only',action='store_true',help='Only observe 20 sim seconds; another authorized test drives the robot')
    a=parser.parse_args()
    if not .5<=a.side_m<=3:parser.error('--side-m must be 0.5..3')
    rclpy.init();node=Probe();phases=[];error=None
    try:
        deadline=time.monotonic()+180
        while not(node.clock and node.ready and node.odom and node.gt and node.inputs['acceleration'] and node.inputs['acceleration_filtered']):
            rclpy.spin_once(node,timeout_sec=.1)
            if time.monotonic()>deadline:
                raise RuntimeError('Missing ready/clock/odom/GT/acceleration data; inspect /diagnostics and verify hack_sol:t4-imu-accel is running')
        if a.observe_only:
            start=node.clock
            while node.clock-start<20:
                rclpy.spin_once(node,timeout_sec=.1)
                if time.monotonic()-node.last_clock_wall>30:raise RuntimeError('clock stalled')
            motion=(start,node.clock);stationary=None
        else:
            # Refuse concurrent command publishers before starting a motion test.
            pubs=node.get_publishers_info_by_topic('/cmd_vel')
            if len(pubs)>1:raise RuntimeError('Other /cmd_vel publisher detected: stop it or use --observe-only')
            phases.append(['initial_stand',*node.phase('Initial stand',3)])
            motion_start=node.clock
            for name,duration,v,w in motion_phases(a.trajectory,a.side_m):
                phases.append([name,*node.phase(name,duration,v,w)])
            motion=(motion_start,node.clock)
            phases.append(['settle',*node.phase('Settle',3)])
            stationary=node.phase('Stationary drift',10)
            phases.append(['stationary',*stationary])
            stationary=(stationary[0],stationary[0]+10.)
    except (Exception,KeyboardInterrupt) as e:
        error=f'{type(e).__name__}: {e}';motion=(0,node.clock or 0);stationary=None
    finally:
        # A repeated callback failure during shutdown must not discard the report.
        try:
            if not a.observe_only:node.send()
            if node.clock is not None:
                end=time.monotonic()+.3
                while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.02)
        except (Exception,KeyboardInterrupt) as e:
            if error is None:error=f'{type(e).__name__}: {e}'
    result={'scope':'LOCAL Gazebo/ROS trial, not official Judge','error':error,
            'build_identity':read_identity(),'trajectory':a.trajectory,
            'acceleration_summary':acceleration_summary(node.inputs,phases),
            'odom_rate':rate(node.odom),'tf_rate':rate(node.tf),
            'frame_errors':node.frame_errors,'invalid_odometry_messages':node.invalid,'invalid_tf_messages':node.invalid_tf,
            'invalid_diagnostic_messages':node.invalid_diagnostics,
            'nonincreasing_odometry_messages':node.nonincreasing_odom,
            'nonincreasing_tf_messages':node.nonincreasing_tf,
            'input_message_counts':{key:len(rows) for key,rows in node.inputs.items()},
            'input_rates':{key:rate(rows) for key,rows in node.inputs.items()},
            'observer_receipt_age':{key:receipt_age(rows) for key,rows in node.input_receipts.items()},
            'invalid_input_messages':node.invalid_inputs}
    result['rates_by_phase']=rates_by_phase({'odom':node.odom,'tf':node.tf,**node.inputs},phases)
    gt=[r for r in node.gt if motion[0]<=r[0]<=motion[1]]
    result['rpe']=rpe(gt,node.odom)
    result['trajectory_error']=trajectory_error(node.gt,node.odom)
    if stationary:
        result['stationary_measurement_window_s']=list(stationary)
        result['drift']=drift(node.odom,*stationary)
        result['actual_robot_drift_during_stop']=drift(node.gt,*stationary)
    odom={round(r[0],6):r for r in node.odom};errors=[]
    for row in node.tf:
        match=odom.get(round(row[0],6))
        if match:
            errors.append([float(np.linalg.norm(np.array(row[1:4])-match[1:4])),
                           float(2*math.acos(np.clip(abs(float(quat(row)@quat(match))),0,1)))])
    result['odom_tf_comparison']={'matched_stamps':len(errors),
        'max_position_error_m':max((r[0] for r in errors),default=None),
        'max_orientation_error_rad':max((r[1] for r in errors),default=None)}
    result['local_trial_pass']=local_trial_pass(result,a.observe_only)
    report={'result':result,'phases':phases,'odom':node.odom,'ground_truth':node.gt,'tf':node.tf,'diagnostics':node.diagnostics,
            'inputs':node.inputs,'input_frames':node.input_frames,
            'input_receipts':node.input_receipts,
            'input_receipt_columns':['message_time_s','observer_latest_clock_s','observer_wall_elapsed_s'],
            'input_columns':{
                'imu':['time','qx','qy','qz','qw','wx','wy','wz'],
                'legs':['time','vx','vy','vz','wx','wy','wz','var_vx','var_vy','var_vz'],
                'lidar':['time','vx','vy','vz','wx','wy','wz','var_vx','var_vy','var_vz'],
                'height':['time','z','var_z'],
                'acceleration':['time','ax','ay','az','var_ax','var_ay','var_az'],
                'acceleration_filtered':['time','ax','ay','az','var_ax','var_ay','var_az']}}
    path=Path(a.output);path.parent.mkdir(parents=True,exist_ok=True)
    temporary=path.with_name(path.name+'.part')
    temporary.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n');temporary.replace(path)
    print(json.dumps(result,indent=2,ensure_ascii=False),flush=True);print('REPORT:',path,flush=True)
    node.destroy_node();rclpy.shutdown()
    return 1 if error else (0 if result['local_trial_pass'] else 2)


if __name__=='__main__':raise SystemExit(main())
