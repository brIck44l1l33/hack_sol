"""Publish IDs from a just-processed image, never a historical ID union."""
import json
import time
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from std_msgs.msg import String

CAMERAS=['/camera','/camera_chin','/camera_left','/camera_right','/camera_rearDown']


class Detector(Node):
    def __init__(self):
        super().__init__('go1_t5_aruco')
        cv2.setNumThreads(1)
        self.bridge=CvBridge();self.latest={};self.seen=set();self.processed=0;self.dropped=0
        self.max_age=float(self.declare_parameter('max_image_age_s',.35).value)
        self.dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        if hasattr(cv2.aruco,'ArucoDetector'):
            self.detector=cv2.aruco.ArucoDetector(self.dictionary,cv2.aruco.DetectorParameters())
        else:
            self.detector=None;self.params=cv2.aruco.DetectorParameters_create()
        self.pub=self.create_publisher(String,'/aruco/detections',10)
        self.status=self.create_publisher(String,'/t5/aruco_status',10)
        qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE)
        self.subs=[self.create_subscription(Image,p+'/image_raw',lambda m,p=p:self.latest.__setitem__(p,m),qos) for p in CAMERAS]
        self.create_timer(.01,self.process)
        self.create_timer(2.,self.report)
        self.next=0

    def process(self):
        # Fair round-robin; retain only one newest frame per camera.
        for _ in CAMERAS:
            prefix=CAMERAS[self.next];self.next=(self.next+1)%len(CAMERAS)
            msg=self.latest.pop(prefix,None)
            if msg is None:continue
            stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
            age=self.get_clock().now().nanoseconds*1e-9-stamp
            if age<-.05 or age>self.max_age:self.dropped+=1;return
            try:
                gray=self.bridge.imgmsg_to_cv2(msg,desired_encoding='mono8')
                if self.detector:corners,ids,_=self.detector.detectMarkers(gray)
                else:corners,ids,_=cv2.aruco.detectMarkers(gray,self.dictionary,parameters=self.params)
                # Detection may itself be late on a loaded machine: recheck before publication.
                age=self.get_clock().now().nanoseconds*1e-9-stamp
                if age>self.max_age:self.dropped+=1;return
                found=sorted(set(int(x) for x in ids.flatten())) if ids is not None else []
                self.seen.update(found);self.processed+=1
                self.pub.publish(String(data=json.dumps({'ids':found},separators=(',',':'))))
            except (cv2.error,ValueError,TypeError) as e:
                self.get_logger().warning('ArUco frame rejected: '+str(e))
            return

    def report(self):
        self.status.publish(String(data=json.dumps({'processed':self.processed,'stale_dropped':self.dropped,
                                                   'unique_seen_internal':sorted(self.seen)})))


def main(args=None):
    rclpy.init(args=args);node=Detector()
    try:rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:node.destroy_node();node.context.try_shutdown()
