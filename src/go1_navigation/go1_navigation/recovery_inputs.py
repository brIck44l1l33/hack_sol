"""Timestamp-preserving recovery input cache with deferred TF retries."""
import math
import threading
from functools import wraps
import numpy as np
from rclpy.time import Time
from tf2_ros import TransformException
from .geometry import yaw,transform_points
from .recovery_geometry import LaserView
from .tf_queue import PendingTF


def serialized(callback):
    @wraps(callback)
    def call(self,*args,**kwargs):
        if not hasattr(self,'recovery_input_lock'):self.recovery_input_lock=threading.RLock()
        with self.recovery_input_lock:return callback(self,*args,**kwargs)
    return call

class RecoveryInputs:
    def init_recovery_inputs(self):
        self.recovery_input_lock=threading.RLock()
        self.use_depth_obstacles=bool(self.declare_parameter('use_depth_obstacles',False).value)
        self.escape_scan=None;self.escape_depth=None;self.escape_depth_stamp=-1.
        self.escape_imu_stamp=-1.;self.escape_upright=False
        self.pending_escape_scan=None;self.pending_escape_depth=None
        self.recovery_input_errors={'scan':'waiting','depth':'waiting','imu':'waiting'}
        self._input_epoch=None;self.input_queues={};self.recovery_input_stats={}
        from rclpy.clock import Clock,ClockType
        self.create_timer(.05,self.retry_recovery_inputs,clock=Clock(clock_type=ClockType.STEADY_TIME))

    def input_error(self,key,reason):
        if not hasattr(self,'recovery_input_errors'):self.recovery_input_errors={}
        self.recovery_input_errors[key]=reason

    def input_clock(self):
        now=self.get_clock().now().nanoseconds*1e-9
        if not hasattr(self,'input_queues'):self.input_queues={};self.recovery_input_stats={}
        if getattr(self,'_input_epoch',None) is not None and now<self._input_epoch-1e-9:
            self.input_queues.clear();self.escape_scan=self.escape_depth=None
            self.escape_depth_stamp=self.escape_imu_stamp=-1.;self.escape_upright=False
            self.pending_escape_scan=self.pending_escape_depth=None
            for stats in self.recovery_input_stats.values():stats.update(received_stamp=None,processed_stamp=None)
            self.input_error('scan','clock_reset');self.input_error('depth','clock_reset')
        self._input_epoch=now
        return now

    def input_queue(self,key):
        if key not in self.input_queues:self.input_queues[key]=PendingTF(.4 if key=='scan' else .5)
        return self.input_queues[key]

    def input_received(self,key,msg,retry):
        stats=self.recovery_input_stats.setdefault(key,{'messages':0,'tf_failures':0,'processed':0,
            'received_stamp':None,'processed_stamp':None,'last_tf_error':None})
        if not retry:
            stats['messages']+=1;stats['received_stamp']=self.sensor_stamp(msg)
        return stats

    def input_pending(self,key,msg,now,error):
        q=self.input_queue(key);q.add(self.sensor_stamp(msg),msg,now)
        setattr(self,'pending_escape_'+key,q.latest)
        stats=self.recovery_input_stats[key];stats['tf_failures']+=1;stats['last_tf_error']=str(error)[:240]
        self.input_error(key,'tf_pending')

    def input_done(self,key,stamp):
        q=self.input_queue(key);q.accepted(stamp);setattr(self,'pending_escape_'+key,q.latest)
        stats=self.recovery_input_stats[key];stats['processed']+=1;stats['processed_stamp']=stamp
        self.input_error(key,'ready')

    def input_invalid(self,key,reason):
        self.input_queue(key).items.clear();setattr(self,'pending_escape_'+key,None);self.input_error(key,reason)

    @serialized
    def recovery_inputs_status(self):
        now=self.get_clock().now().nanoseconds*1e-9;out={}
        for key in ('scan','depth'):
            stats=dict(getattr(self,'recovery_input_stats',{}).get(key,{}))
            for field in ('received','processed'):
                stamp=stats.get(field+'_stamp');stats[field+'_age_sim_s']=None if stamp is None else now-stamp
            q=getattr(self,'input_queues',{}).get(key)
            stats.update(required=key=='scan' or getattr(self,'use_depth_obstacles',False),
                pending=len(q.items) if q else 0,expired=q.expired if q else 0,
                overflow=q.overflow if q else 0,error=getattr(self,'recovery_input_errors',{}).get(key,'waiting'))
            out[key]=stats
        return out

    @serialized
    def retry_recovery_inputs(self):
        now=self.input_clock()
        for key,callback in (('scan',self.on_escape_scan),('depth',self.on_escape_depth)):
            q=self.input_queue(key)
            for msg in q.retry_batch(now):callback(msg,_retry=True)
            setattr(self,'pending_escape_'+key,q.latest)

    @serialized
    def recovery_inputs_problem(self):
        now=self.input_clock()
        inputs=[('scan',self.escape_scan,getattr(self.escape_scan,'stamp',-1.),.4)]
        if getattr(self,'use_depth_obstacles',False):inputs.append(('depth',self.escape_depth,self.escape_depth_stamp,.5))
        for key,value,stamp,limit in inputs:
            if value is None:return key+'_missing:'+getattr(self,'recovery_input_errors',{}).get(key,'waiting')
            if not -.05<=now-stamp<=limit:return key+'_not_fresh'
        if not self.escape_upright or not -.05<=now-self.escape_imu_stamp<=.25:return 'imu_not_level_or_fresh'
        return None

    @staticmethod
    def sensor_stamp(msg):
        return msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9

    @serialized
    def on_escape_imu(self,msg):
        self.input_clock()
        q=msg.orientation;n=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w
        valid=math.isfinite(n) and n>1e-8 and msg.orientation_covariance[0]>=0
        self.escape_upright=valid and 1-2*(q.x*q.x+q.y*q.y)/n>math.cos(.12)
        self.escape_imu_stamp=self.sensor_stamp(msg) if valid else -1.
        self.input_error('imu','ready' if valid else 'invalid_orientation')

    @serialized
    def on_escape_scan(self,msg,_retry=False):
        now=self.input_clock();t=self.sensor_stamp(msg);self.input_received('scan',msg,_retry)
        if not -.05<=now-t<=.4:self.input_error('scan','sample_not_fresh');return
        if self.escape_scan is not None and self.escape_scan.stamp<=now+.05 and t<self.escape_scan.stamp:
            self.input_queue('scan').accepted(self.escape_scan.stamp);return
        values=(msg.angle_min,msg.angle_increment,msg.range_min,msg.range_max)
        if not all(math.isfinite(v) for v in values) or msg.angle_increment<=0 or msg.range_min<0 or msg.range_max<=msg.range_min or len(msg.ranges)<3 or msg.angle_increment*(len(msg.ranges)-1)>2*math.pi+.01:
            self.escape_scan=None;self.input_invalid('scan','invalid_scan_geometry');return
        try:
            tf=self.buffer.lookup_transform('odom',msg.header.frame_id,Time.from_msg(msg.header.stamp))
            q=tf.transform.rotation;n=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w
            if not math.isfinite(n) or n<1e-8 or 1-2*(q.x*q.x+q.y*q.y)/n<math.cos(.12):
                self.escape_scan=None;self.input_invalid('scan','scan_plane_not_level');return
            tr=tf.transform.translation
            self.escape_scan=LaserView(self.sensor_stamp(msg),(tr.x,tr.y),yaw(q),
                msg.angle_min,msg.angle_increment,msg.range_min,msg.range_max,np.asarray(msg.ranges,dtype=float))
            self.input_done('scan',t)
        except TransformException as error:
            self.input_pending('scan',msg,now,error)
        except (ValueError,TypeError):
            self.escape_scan=None;self.input_invalid('scan','invalid_scan')

    @serialized
    def on_escape_depth(self,msg,_retry=False):
        now=self.input_clock();t=self.sensor_stamp(msg);self.input_received('depth',msg,_retry)
        if not -.05<=now-t<=.5:self.input_error('depth','sample_not_fresh');return
        if self.escape_depth_stamp<=now+.05 and t<self.escape_depth_stamp:
            self.input_queue('depth').accepted(self.escape_depth_stamp);return
        try:
            if msg.point_step!=12 or msg.height!=1 or msg.row_step!=len(msg.data) or len(msg.data)!=12*msg.width:
                raise ValueError('invalid depth layout')
            if [(f.name,f.offset,f.datatype,f.count) for f in msg.fields]!=[
                ('x',0,7,1),('y',4,7,1),('z',8,7,1)]:raise ValueError('invalid depth fields')
            points=np.frombuffer(msg.data,dtype='>f4' if msg.is_bigendian else '<f4').reshape(-1,3).copy()
            if not np.isfinite(points).all():raise ValueError('invalid depth values')
            if msg.header.frame_id!='odom':
                tf=self.buffer.lookup_transform('odom',msg.header.frame_id,Time.from_msg(msg.header.stamp))
                points=transform_points(points,tf)
            self.escape_depth=points;self.escape_depth_stamp=self.sensor_stamp(msg)
            self.input_done('depth',t)
        except TransformException as error:
            self.input_pending('depth',msg,now,error)
        except (ValueError,TypeError,BufferError):
            self.escape_depth=None;self.escape_depth_stamp=-1.;self.input_invalid('depth','invalid_cloud_layout_or_values')

