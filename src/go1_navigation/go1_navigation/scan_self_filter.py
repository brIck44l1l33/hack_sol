"""T5-only /scan -> /t5/scan_filtered, preserving sensor time and metadata."""
import copy
import json
import math
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener, TransformException
from .self_filter import filter_ranges
from .tf_queue import PendingTF


class ScanSelfFilter(Node):
    def __init__(self):
        super().__init__('go1_t5_scan_self_filter')
        self.length = float(self.declare_parameter('body_length_m', .3762).value)
        self.width = float(self.declare_parameter('body_width_m', .0935).value)
        self.padding = float(self.declare_parameter('padding_m', .03).value)
        self.max_age = float(self.declare_parameter('max_scan_age_s', .4).value)
        self.future_tolerance = float(self.declare_parameter('future_tolerance_s', .05).value)
        dimensions = (self.length, self.width, self.padding, self.max_age, self.future_tolerance)
        if (not all(math.isfinite(x) for x in dimensions)
                or self.length <= 0 or self.width <= 0 or self.padding < 0
                or self.max_age <= 0 or self.future_tolerance < 0):
            raise ValueError('invalid scan self-filter parameters')
        self.buffer = Buffer(cache_time=Duration(seconds=5.))
        self.listener = TransformListener(self.buffer, self)
        output_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.filtered_pub = self.create_publisher(LaserScan, '/t5/scan_filtered', output_qos)
        self.status_pub = self.create_publisher(String, '/t5/scan_filter_status', 10)
        self.frames_published = 0
        self.frames_rejected = 0
        self.last_stamp = None
        self.last_details = {'state': 'waiting_for_scan'}
        self.scan_subscription = self.create_subscription(
            LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.status_timer = self.create_timer(1., self.publish_status)
        self.pending_scans = PendingTF(self.max_age)
        self.scan_epoch = None
        self.retry_timer = self.create_timer(.05, self.retry_scans)
        self.get_logger().info(
            'T5 scan self-mask: trunk XY %.4f x %.4f m, padding %.3f m; '
            '/scan -> /t5/scan_filtered' % (self.length, self.width, self.padding))

    def scan_clock(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if not hasattr(self, 'pending_scans'):
            self.pending_scans = PendingTF(self.max_age)
        if getattr(self, 'scan_epoch', None) is not None and now < self.scan_epoch - 1e-9:
            self.pending_scans.items.clear()
            self.last_stamp = None
        self.scan_epoch = now
        return now

    def retry_scans(self):
        now = self.scan_clock()
        for msg in self.pending_scans.retry_batch(now):
            self.on_scan(msg, _retry=True)

    def on_scan(self, msg, _retry=False):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        now = self.scan_clock()
        if self.last_stamp is not None and t <= self.last_stamp:
            self.pending_scans.accepted(self.last_stamp)
            return
        if not msg.header.frame_id or not -self.future_tolerance <= now - t <= self.max_age:
            self.frames_rejected += 1
            self.last_details = {'state': 'invalid_frame_or_scan_age'}
            return
        try:
            # One timestamp, no odom-based time shift: mask the robot where
            # it was when the range readings were measured.
            tf = self.buffer.lookup_transform(
                'trunk', msg.header.frame_id, Time.from_msg(msg.header.stamp))
            ranges, count, examples = filter_ranges(
                msg.ranges, msg.angle_min, msg.angle_increment,
                msg.range_min, msg.range_max, tf,
                self.length, self.width, self.padding)
        except TransformException:
            self.pending_scans.add(t, msg, now)
            if not _retry:self.frames_rejected += 1
            self.last_details = {'state': 'sensor_to_trunk_tf_unavailable'}
            # Retry the original measured timestamp after TF arrives.
            # Source timeout still stops motion if no usable scan is available.
            return
        except (ValueError, TypeError, OverflowError) as error:
            self.frames_rejected += 1
            self.last_details = {'state': 'invalid_scan', 'reason': str(error)}
            return
        out = copy.deepcopy(msg)
        out.ranges = ranges.tolist()
        self.filtered_pub.publish(out)
        self.frames_published += 1
        self.last_stamp = t
        self.pending_scans.accepted(t)
        self.last_details = {
            'state': 'filtering', 'source_frame': msg.header.frame_id,
            'removed_points': count, 'total_beams': len(msg.ranges),
            'removed_trunk_xyz': examples}

    def publish_status(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        value = dict(self.last_details, version='0.1.43',
                     frames_published=self.frames_published,
                     frames_rejected=self.frames_rejected,
                     scan_stamp_sim_s=self.last_stamp,
                     scan_age_sim_s=None if self.last_stamp is None else now - self.last_stamp,
                     body_xy_m=[self.length, self.width], padding_m=self.padding,
                     mask_type='trunk_xy_projection')
        self.status_pub.publish(String(data=json.dumps(value)))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ScanSelfFilter()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
            node.context.try_shutdown()
        elif rclpy.ok():
            rclpy.shutdown()
