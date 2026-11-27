"""Actual publish callback: data age is preserved, absent depth is not refreshed."""
import importlib
import sys
import types
import unittest
from types import SimpleNamespace as S
from unittest.mock import patch
import numpy as np

class Cloud:pass
class Field:
    FLOAT32=7
    def __init__(self,**kw):self.__dict__.update(kw)

class PerceptionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        names=['rclpy','rclpy.node','rclpy.executors','rclpy.qos','rclpy.duration','rclpy.time','tf2_ros',
               'sensor_msgs','sensor_msgs.msg','std_msgs','std_msgs.msg']
        mods={n:types.ModuleType(n) for n in names}
        mods['rclpy.node'].Node=object
        mods['rclpy.executors'].ExternalShutdownException=Exception
        mods['rclpy.qos'].QoSProfile=object;mods['rclpy.qos'].ReliabilityPolicy=object
        mods['rclpy.duration'].Duration=object
        class FakeTime:
            def __init__(self,seconds=0.):self.seconds=seconds
            def to_msg(self):return S(sec=int(self.seconds),nanosec=round((self.seconds-int(self.seconds))*1e9))
            @classmethod
            def from_msg(cls,msg):return cls(msg.sec+msg.nanosec*1e-9)
        mods['rclpy.time'].Time=FakeTime
        mods['tf2_ros'].Buffer=object;mods['tf2_ros'].TransformListener=object;mods['tf2_ros'].TransformException=LookupError
        for k in ('Image','CameraInfo'):setattr(mods['sensor_msgs.msg'],k,object)
        mods['sensor_msgs.msg'].PointCloud2=Cloud;mods['sensor_msgs.msg'].PointField=Field
        mods['std_msgs.msg'].Header=lambda **kw:S(**kw);mods['std_msgs.msg'].String=lambda **kw:S(**kw)
        with patch.dict(sys.modules,mods):cls.module=importlib.import_module('go1_navigation.perception')

    def node(self):
        n=self.module.Perception.__new__(self.module.Perception);n.depth_valid_fraction={}
        n.get_clock=lambda:S(now=lambda:S(nanoseconds=10_000_000_000,to_msg=lambda:S(sec=10,nanosec=0)))
        n.max_age=.4;n.dropped=0;n.clouds={};n.latest={};n.pending={};n.info={};n.next=0
        self.cloud=[];self.health=[]
        n.pub=S(publish=self.cloud.append);n.health=S(publish=self.health.append)
        n.status=S(publish=lambda _:None);n.diagnostics=S(publish=lambda _:None)
        def unavailable(*args):raise LookupError()
        n.buffer=S(lookup_transform=unavailable)
        return n

    def test_cloud_header_keeps_oldest_included_camera_stamp(self):
        import json
        n=self.node();n.clouds={'/camera':(9.9,np.array([[1.,0.,.1]])),
                               '/camera_left':(9.7,np.array([[1.,1.,.1]]))}
        n.publish();msg=self.cloud[-1]
        self.assertEqual(msg.header.stamp.sec,9);self.assertEqual(msg.header.stamp.nanosec,700000000)
        value=json.loads(self.health[-1].data)
        self.assertEqual(value['camera_stamp_sim_s']['/camera_left'],9.7)

    def test_absent_or_stale_cloud_is_not_republished_as_fresh(self):
        n=self.node();n.clouds={'/camera':(9.,np.empty((0,3)))}
        n.publish();self.assertEqual(self.cloud,[]);self.assertEqual(self.health,[])

    def test_tf_pending_frame_is_not_starved_by_newer_camera_images(self):
        n=self.node();n.stride=1;n.min_height=.06;n.max_height=2.
        def image(t):
            return S(header=S(stamp=S(sec=int(t),nanosec=round((t-int(t))*1e9)),frame_id='camera_optical'),
                encoding='32FC1',height=1,width=1,step=4,is_bigendian=False,data=np.array([1.],dtype='<f4').tobytes())
        old=image(9.9);new=image(10.)
        n.info['/camera']=S(width=1,height=1,k=[1.,0.,0.,0.,1.,0.,0.,0.,1.])
        n.latest['/camera']=old
        calls=[]
        transform=S(transform=S(translation=S(x=0.,y=0.,z=.28),rotation=S(x=0.,y=0.,z=0.,w=1.)))
        def lookup(*args):
            calls.append(args)
            if len(calls)==1:raise LookupError()
            return transform
        n.buffer=S(lookup_transform=lookup)
        n.process();self.assertIs(n.pending['/camera'],old)
        n.latest['/camera']=new
        n.process()
        self.assertNotIn('/camera',n.pending)
        self.assertIs(n.latest['/camera'],new)
        self.assertAlmostEqual(n.clouds['/camera'][0],9.9)
