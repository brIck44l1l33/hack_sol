import math
import sys
import unittest
from types import SimpleNamespace as S
from unittest.mock import patch
from go1_navigation.scene_tf import aligned_transforms


class Error(Exception):pass


class Time:
    def __init__(self,stamp=None):self.stamp=stamp
    @staticmethod
    def from_msg(stamp):return Time(stamp.sec+stamp.nanosec*1e-9)


def tf(stamp):
    sec=math.floor(stamp)
    return S(header=S(stamp=S(sec=sec,nanosec=round((stamp-sec)*1e9))),
        transform=S(translation=S(x=0.,y=0.,z=0.),rotation=S(x=0.,y=0.,z=0.,w=1.)))


class SceneTimeTests(unittest.TestCase):
    def owner(self,body=9.98,latest=10.2,query_error=False,query_offset=0.):
        calls=[]
        def lookup(target,source,time):
            calls.append((target,source,time.stamp))
            if target=='odom':return tf(body)
            if time.stamp is None:return tf(latest)
            if query_error:raise Error('extrapolation for requested body stamp')
            return tf(time.stamp+query_offset)
        return S(buffer=S(lookup_transform=lookup)),calls

    def run_query(self,owner):
        with patch.dict(sys.modules,{'rclpy.time':S(Time=Time),'tf2_ros':S(TransformException=Error)}):
            return aligned_transforms(owner,10.)

    def test_future_dated_latest_is_not_mistaken_for_the_queried_scene_time(self):
        owner,calls=self.owner()
        body,h,reason=self.run_query(owner)
        self.assertEqual(reason,'ready');self.assertIsNotNone(body)
        self.assertAlmostEqual(calls[1][2],9.98)
        self.assertAlmostEqual(owner.scene_transform_status['map_odom_query_stamp_sim_s'],9.98)
        self.assertAlmostEqual(owner.scene_transform_status['latest_map_odom_age_sim_s'],-.2)
        self.assertTrue(owner.scene_transform_status['latest_would_fail_023'])

    def test_future_sample_does_not_allow_fallback_when_query_cannot_interpolate(self):
        owner,calls=self.owner(query_error=True)
        body,h,reason=self.run_query(owner)
        self.assertIsNone(body);self.assertIsNone(h);self.assertEqual(reason,'scene_tf_pending')
        self.assertIn('extrapolation',owner.scene_transform_status['error'])

    def test_stale_transform_does_not_become_fresh_by_relabeling(self):
        owner,calls=self.owner(latest=9.,query_error=True)
        self.assertIsNone(self.run_query(owner)[0])
        self.assertEqual(owner.scene_transform_status['latest_map_odom_age_sim_s'],1.)

    def test_stale_future_or_zero_body_time_keeps_movement_disabled(self):
        for stamp in (9.4,10.1,0.):
            owner,calls=self.owner(body=stamp)
            self.assertEqual(self.run_query(owner)[2],'body_tf_not_fresh')
            self.assertFalse(any(target=='map' and time is not None for target,source,time in calls))

    def test_different_returned_time_is_rejected(self):
        owner,calls=self.owner(query_offset=.1)
        self.assertEqual(self.run_query(owner)[2],'scene_tf_time_mismatch')

    def test_latest_metadata_is_evidence_only(self):
        owner,calls=self.owner(latest=9.99)
        self.assertEqual(self.run_query(owner)[2],'ready')
        self.assertFalse(owner.scene_transform_status['latest_would_fail_023'])
