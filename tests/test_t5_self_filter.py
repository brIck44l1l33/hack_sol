"""Self hits are removed without hiding corridor walls or inventing free rays."""
import copy
import importlib
import math
import pathlib
import sys
import types
import unittest
from types import SimpleNamespace as S
from unittest.mock import patch
import numpy as np
import yaml
from go1_navigation.self_filter import filter_ranges

ROOT = pathlib.Path(__file__).resolve().parents[1]


def transform(x=.22, y=0., z=.11, yaw=0.):
    return S(transform=S(translation=S(x=x, y=y, z=z),
                         rotation=S(x=0., y=0., z=math.sin(yaw / 2), w=math.cos(yaw / 2))))


class SelfMask(unittest.TestCase):
    def filtered(self, ranges, angle=0., increment=.01, tf=None):
        return filter_ranges(ranges, angle, increment, .12, 20.,
                             tf or transform(), .3762, .0935, .02)

    def test_reported_points_inside_body_projection_are_removed(self):
        for x, y in ((-.176, -.008), (-.169, -.014), (-.186, -.019),
                     (-.194, -.026), (-.181, -.029)):
            dx, dy = x - .22, y
            out, count, examples = self.filtered([math.hypot(dx, dy)], math.atan2(dy, dx))
            self.assertEqual(count, 1)
            self.assertTrue(math.isnan(out[0]))
            np.testing.assert_allclose(examples[0][:2], [x, y], atol=1e-4)

    def test_new_padding_covers_the_two_reported_edge_returns(self):
        for x,y in ((-.209,.049),(-.211,0.)):
            dx,dy=x-.22,y
            out,count,_=filter_ranges([math.hypot(dx,dy)],math.atan2(dy,dx),.01,
                                     .12,20.,transform(),.3762,.0935,.03)
            self.assertEqual(count,1)
            self.assertTrue(math.isnan(out[0]))
        # A real return immediately outside the new central mask remains visible.
        out,count,_=filter_ranges([.45],math.pi,.01,.12,20.,transform(),.3762,.0935,.03)
        self.assertEqual(count,0)
        self.assertAlmostEqual(out[0],.45,places=6)

    def test_walls_and_obstacles_outside_body_are_kept(self):
        for x, y in ((.5, 0.), (-.5, 0.), (.22, .5), (.22, -.5),
                     (-.3, .12), (-.1, .12)):
            dx, dy = x - .22, y
            r = math.hypot(dx, dy)
            out, count, _ = self.filtered([r], math.atan2(dy, dx))
            self.assertEqual(count, 0)
            self.assertAlmostEqual(out[0], r, places=6)

    def test_invalid_readings_and_beam_indices_are_preserved(self):
        original = np.array([np.nan, np.inf, -np.inf, .05, 25., .4, 1.], dtype=np.float32)
        out, count, _ = self.filtered(original, math.pi)
        self.assertEqual(len(out), len(original))
        self.assertEqual(count, 1)
        np.testing.assert_array_equal(out[:5], original[:5])
        self.assertTrue(math.isnan(out[5]))
        self.assertEqual(out[6], original[6])
        self.assertEqual(original[5], np.float32(.4))

    def test_rotated_translated_sensor_is_transformed_before_masking(self):
        # Local +Y becomes trunk -X: (.22, 0) -> (-.18, 0).
        out, count, _ = self.filtered([.4], math.pi / 2, tf=transform(yaw=math.pi / 2))
        self.assertEqual(count, 1)
        self.assertTrue(math.isnan(out[0]))

    def test_exact_body_boundary_mask_and_immediately_outside(self):
        half_length = .3762 / 2 + .02
        for x, expected in ((-half_length + 1e-4, 1), (-half_length - 1e-4, 0)):
            _, count, _ = self.filtered([.22 - x], math.pi)
            self.assertEqual(count, expected)

    def test_invalid_geometry_is_rejected(self):
        with self.assertRaises(ValueError):
            self.filtered([.4], tf=transform(x=float('nan')))
        with self.assertRaises(ValueError):
            self.filtered([.4, .5], increment=0.)

    def test_empty_scan_does_not_make_fake_obstacles(self):
        out, count, examples = self.filtered([])
        self.assertEqual(len(out), 0)
        self.assertEqual(count, 0)
        self.assertEqual(examples, [])


class ScanCallback(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        names = ('rclpy', 'rclpy.node', 'rclpy.time', 'rclpy.duration', 'rclpy.qos',
                 'rclpy.executors', 'sensor_msgs', 'sensor_msgs.msg', 'std_msgs',
                 'std_msgs.msg', 'tf2_ros')
        mods = {name: types.ModuleType(name) for name in names}
        mods['rclpy.node'].Node = object
        class FakeTime:
            @classmethod
            def from_msg(cls, msg):
                return S(nanoseconds=msg.sec * 10**9 + msg.nanosec)
        mods['rclpy.time'].Time = FakeTime
        mods['rclpy.duration'].Duration = object
        for name in ('QoSProfile', 'ReliabilityPolicy', 'qos_profile_sensor_data'):
            setattr(mods['rclpy.qos'], name, object)
        mods['rclpy.executors'].ExternalShutdownException = type('ExternalShutdownException', (Exception,), {})
        mods['sensor_msgs.msg'].LaserScan = object
        mods['std_msgs.msg'].String = lambda **kwargs: S(**kwargs)
        mods['tf2_ros'].Buffer = object
        mods['tf2_ros'].TransformListener = object
        mods['tf2_ros'].TransformException = LookupError
        with patch.dict(sys.modules, mods):
            cls.module = importlib.import_module('go1_navigation.scan_self_filter')

    def setUp(self):
        self.out = []
        self.lookups = []
        self.node = self.module.ScanSelfFilter.__new__(self.module.ScanSelfFilter)
        n = self.node
        n.length = .3762; n.width = .0935; n.padding = .02
        n.max_age = .4; n.future_tolerance = .05
        n.frames_published = 0; n.frames_rejected = 0; n.last_stamp = None
        n.last_details = {}
        n.get_clock = lambda: S(now=lambda: S(nanoseconds=10_000_000_000))
        def lookup(*args):
            self.lookups.append(args)
            return transform()
        n.buffer = S(lookup_transform=lookup)
        n.filtered_pub = S(publish=self.out.append)
        self.msg = S(header=S(stamp=S(sec=9, nanosec=900000000), frame_id='base_scan'),
                     ranges=[.4, 1.], angle_min=math.pi, angle_increment=.01,
                     range_min=.12, range_max=20., angle_max=math.pi+.01,
                     time_increment=0., scan_time=.05, intensities=[10., 20.])

    def test_timestamp_metadata_and_input_message_are_preserved(self):
        before = copy.deepcopy(self.msg)
        self.node.on_scan(self.msg)
        self.assertEqual(len(self.out), 1)
        out = self.out[0]
        self.assertEqual(out.header, before.header)
        self.assertEqual(out.intensities, before.intensities)
        for key in ('angle_min', 'angle_max', 'angle_increment', 'scan_time',
                    'time_increment', 'range_min', 'range_max'):
            self.assertEqual(getattr(out, key), getattr(before, key))
        self.assertEqual(self.msg, before)
        self.assertTrue(math.isnan(out.ranges[0]))
        self.assertEqual(self.lookups[0][:2], ('trunk', 'base_scan'))
        self.assertEqual(self.lookups[0][2].nanoseconds, 9_900_000_000)

    def test_missing_transform_does_not_publish_an_empty_or_raw_scan(self):
        def missing(*args):
            raise LookupError()
        self.node.buffer = S(lookup_transform=missing)
        self.node.on_scan(self.msg)
        self.assertEqual(self.out, [])
        self.assertEqual(self.node.frames_rejected, 1)

    def test_delayed_tf_is_retried_with_the_original_stamp(self):
        good=self.node.buffer
        self.node.buffer=S(lookup_transform=lambda *a:(_ for _ in ()).throw(LookupError()))
        self.node.on_scan(self.msg)
        self.assertEqual(self.out,[])
        self.node.buffer=good;self.node.retry_scans()
        self.assertEqual(len(self.out),1)
        self.assertEqual(self.out[0].header.stamp,self.msg.header.stamp)
        self.assertEqual(self.node.pending_scans.items,[])

    def test_old_tf_pending_scan_cannot_regress_a_newer_published_scan(self):
        old=copy.deepcopy(self.msg);old.header.stamp.nanosec=800000000
        good=self.node.buffer
        self.node.buffer=S(lookup_transform=lambda *a:(_ for _ in ()).throw(LookupError()))
        self.node.on_scan(old)
        self.node.buffer=good;self.node.on_scan(self.msg);self.node.on_scan(old)
        self.node.retry_scans()
        self.assertEqual(len(self.out),1)
        self.assertEqual(self.node.last_stamp,9.9)

    def test_stale_future_and_missing_frame_do_not_get_fresh_headers(self):
        for stamp, frame in ((8, 'base_scan'), (12, 'base_scan'), (9, '')):
            self.msg.header.stamp.sec = stamp
            self.msg.header.frame_id = frame
            self.node.on_scan(self.msg)
        self.assertEqual(self.out, [])
        self.assertEqual(self.node.frames_rejected, 3)


class Routing(unittest.TestCase):
    def test_navigation_consumes_filtered_scan_but_raw_topic_is_retained(self):
        base = ROOT/'src/go1_navigation'
        nav = yaml.safe_load((base/'config/nav2.yaml').read_text())['t5_nav']
        for name in ('local_costmap', 'global_costmap'):
            source = nav[name][name]['ros__parameters']['obstacle_layer']['scan']
            self.assertEqual(source['topic'], '/t5/scan_filtered')
        monitor = nav['collision_monitor']['ros__parameters']
        self.assertEqual(monitor['scan']['topic'], '/t5/scan_filtered')
        self.assertEqual(monitor['StopZone']['action_type'], 'stop')
        slam = yaml.safe_load((base/'config/slam.yaml').read_text())
        self.assertEqual(slam['slam_toolbox']['ros__parameters']['scan_topic'], '/t5/scan_filtered')
        self.assertIn("'scan_self_filter','go1_t5_scan_self_filter'", (base/'launch/t5_navigation.launch.py').read_text())


if __name__ == '__main__':
    unittest.main()
