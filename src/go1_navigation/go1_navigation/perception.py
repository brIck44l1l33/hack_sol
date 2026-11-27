"""T5-only depth filtering. RGB-D geometry, floor removal and self masking."""
import math
import json
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile,ReliabilityPolicy
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros import Buffer,TransformListener,TransformException
from sensor_msgs.msg import Image,CameraInfo,PointCloud2,PointField
from std_msgs.msg import Header,String
from .geometry import transform_points,rotation

CAMERAS=['/camera','/camera_chin','/camera_left','/camera_right','/camera_rearDown']


class Perception(Node):
    def __init__(self):
        super().__init__('go1_t5_perception')
        self.buffer=Buffer(cache_time=Duration(seconds=5.));self.listener=TransformListener(self.buffer,self)
        self.info={};self.latest={};self.pending={};self.clouds={};self.depth_valid_fraction={};self.next=0;self.dropped=0
        self.stride=int(self.declare_parameter('pixel_stride',6).value)
        self.max_age=float(self.declare_parameter('max_depth_age_s',.4).value)
        self.min_height=float(self.declare_parameter('min_obstacle_height_m',.06).value)
        self.max_height=float(self.declare_parameter('max_obstacle_height_m',.8).value)
        self.pub=self.create_publisher(PointCloud2,'/t5/obstacles',10)
        self.status=self.create_publisher(String,'/t5/perception_status',10)
        self.diagnostics=self.create_publisher(String,'/t5/perception_diagnostics',10)
        self.health=self.create_publisher(String,'/t5/perception_health',10)
        qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE)
        self.subs=[]
        for p in CAMERAS:
            self.subs.append(self.create_subscription(CameraInfo,p+'/depth/camera_info',lambda m,p=p:self.info.__setitem__(p,m),qos))
            self.subs.append(self.create_subscription(Image,p+'/depth/image_raw',lambda m,p=p:self.latest.__setitem__(p,m),qos))
        self.create_timer(.02,self.process)
        self.create_timer(.1,self.publish)

    def process(self):
        now=self.get_clock().now().nanoseconds*1e-9
        for _ in CAMERAS:
            p=CAMERAS[self.next];self.next=(self.next+1)%len(CAMERAS)
            msg=self.pending.pop(p,None)
            if msg is None:msg=self.latest.pop(p,None)
            if msg is None:continue
            t=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
            if p not in self.info or not -.05<=now-t<=self.max_age:
                self.dropped+=1;return
            try:
                if msg.encoding!='32FC1':raise ValueError('expected 32FC1 depth')
                info=self.info[p]
                if info.width!=msg.width or info.height!=msg.height:raise ValueError('depth calibration size mismatch')
                fx,fy,cx,cy=info.k[0],info.k[4],info.k[2],info.k[5]
                if fx<=0 or fy<=0:raise ValueError('invalid camera intrinsics')
                dtype=np.dtype('>f4' if msg.is_bigendian else '<f4')
                depth=np.ndarray((msg.height,msg.width),dtype=dtype,buffer=msg.data,strides=(msg.step,4))
                z=np.asarray(depth[::self.stride,::self.stride],dtype=float)
                vv,uu=np.mgrid[0:msg.height:self.stride,0:msg.width:self.stride]
                valid=np.isfinite(z)&(z>.12)&(z<4.)
                points=np.column_stack(((uu[valid]-cx)*z[valid]/fx,(vv[valid]-cy)*z[valid]/fy,z[valid]))
                stamp=Time.from_msg(msg.header.stamp)
                camera=self.buffer.lookup_transform('odom',msg.header.frame_id,stamp)
                body=self.buffer.lookup_transform('odom','trunk',stamp)
                world=transform_points(points,camera)
                tr=body.transform.translation
                local=(world-np.array([tr.x,tr.y,tr.z]))@rotation(body.transform.rotation)
                self_mask=(np.abs(local[:,0])<.38)&(np.abs(local[:,1])<.25)&(local[:,2]<.18)
                feet=[]
                for name in ('FL_foot','FR_foot','RL_foot','RR_foot'):
                    try:feet.append(self.buffer.lookup_transform('odom',name,stamp).transform.translation.z)
                    except TransformException:pass
                # Foot center is above the surface by the collision sphere radius (~2cm).
                floor=float(np.mean(sorted(feet)[:2]))-.02 if len(feet)>=2 else tr.z-.28
                height=world[:,2]-floor
                world=world[(~self_mask)&(height>=self.min_height)&(height<=self.max_height)]
                if len(world):
                    _,indices=np.unique(np.floor(world/.04).astype(np.int32),axis=0,return_index=True)
                    world=world[indices]
                self.depth_valid_fraction[p]=float(np.count_nonzero(valid)/valid.size) if valid.size else 0.
                self.clouds[p]=(t,world)
            except TransformException:
                # Keep one TF-pending frame independently of the newest image. Otherwise
                # a faster image callback can repeatedly replace it before TF catches up.
                self.pending[p]=msg
            except (ValueError,TypeError,BufferError) as e:
                self.dropped+=1
                self.get_logger().debug('depth rejected: '+str(e))
            return

    def publish(self):
        now=self.get_clock().now();t=now.nanoseconds*1e-9
        valid=[(stamp,points) for stamp,points in self.clouds.values() if 0<=t-stamp<=self.max_age]
        if not valid:return  # Never make absent depth look like a fresh empty observation.
        pts=np.concatenate([x[1] for x in valid]).astype('<f4')
        # Points are in the fixed odom frame; retain the oldest included sensor
        # stamp rather than making repeated old points appear newly measured.
        oldest=min(x[0] for x in valid)
        msg=PointCloud2();msg.header=Header(stamp=Time(seconds=oldest).to_msg(),frame_id='odom')
        msg.height=1;msg.width=len(pts);msg.is_bigendian=False;msg.is_dense=True
        msg.fields=[PointField(name=name,offset=i*4,datatype=PointField.FLOAT32,count=1) for i,name in enumerate(('x','y','z'))]
        msg.point_step=12;msg.row_step=12*len(pts);msg.data=pts.tobytes()
        self.pub.publish(msg)
        self.health.publish(String(data=json.dumps({'stamp_sim_s':t,
            'camera_stamp_sim_s':{name:value[0] for name,value in self.clouds.items()},
            'camera_valid_depth_fraction':{name:self.depth_valid_fraction.get(name,0.) for name in self.clouds}})))
        self.status.publish(String(data='fresh_cameras='+str(len(valid))+' rejected='+str(self.dropped)))
        details={'version':'0.1.43','fresh_cameras':len(valid),'rejected':self.dropped,
                 'camera_age_sim_s':{name:t-value[0] for name,value in self.clouds.items()},
                 'points':len(pts)}
        try:
            body=self.buffer.lookup_transform('odom','trunk',Time())
            tr=body.transform.translation
            local=(pts-np.array([tr.x,tr.y,tr.z]))@rotation(body.transform.rotation)
            for name,x0,x1,y0,y1 in (('stop',-.395,.395,-.265,.265),):
                inside=local[(local[:,0]>x0)&(local[:,0]<x1)&(local[:,1]>y0)&(local[:,1]<y1)
                             &(local[:,2]>=-.6)&(local[:,2]<=1.)]
                details[name+'_depth_points']=len(inside)
                nearest=inside[np.argsort(np.linalg.norm(inside[:,:2],axis=1))[:5]]
                details[name+'_nearest_trunk_xyz']=nearest.tolist()
            details['reference_box_half_size_m']=[.395,.265]
            details['zone_counts_note']='Fixed reference box, not current StopZone. Actual zone counts are in the external probe.'
        except TransformException:
            details['zone_counts_note']='TF unavailable; no zone counts'
        self.diagnostics.publish(String(data=json.dumps(details)))


def main(args=None):
    rclpy.init(args=args);node=Perception()
    try:rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:node.destroy_node();node.context.try_shutdown()
