import math
import unittest
import numpy as np
from go1_navigation.lateral_release import prove_lateral_route,lateral_release_choices
from go1_navigation.egress_runtime import check_scene
from test_t5_checked_retreat import scene


class LateralReleaseGeometryTests(unittest.TestCase):
    def overlapping(self):
        # Synthetic geometry matching the reported signed envelope overlap,
        # not a reconstruction of the missing original sensor point cloud.
        return scene([(2.30,2.+.245-.0360944498)])

    def test_reported_depth_is_rejected_by_old_egress_and_released_to_right(self):
        data=self.overlapping()
        self.assertEqual(check_scene(data,data['pose'],(0.,-.1))[1],'overlap_too_deep')
        ok,why,_=prove_lateral_route(data,data['pose'],-1,.49)
        self.assertTrue(ok,why)

    def test_moving_toward_existing_overlap_is_rejected(self):
        data=self.overlapping()
        self.assertFalse(prove_lateral_route(data,data['pose'],1,.49)[0])

    def test_contact_can_clear_over_whole_episode_not_necessarily_first_10cm(self):
        data=scene([(2.+.385-.036,2.)])
        self.assertTrue(prove_lateral_route(data,data['pose'],-1,.49)[0])
        self.assertFalse(prove_lateral_route(data,data['pose'],-1,.10)[0])

    def test_real_deep_body_intersection_is_not_waived(self):
        data=scene([(2.,2.)])
        self.assertFalse(prove_lateral_route(data,data['pose'],-1,.49)[0])

    def test_second_wall_halfway_through_body_width_blocks_whole_exit(self):
        data=self.overlapping();data['points']=np.r_[data['points'],[[2.,1.40]]]
        self.assertFalse(prove_lateral_route(data,data['pose'],-1,.49)[0])

    def test_unknown_new_strip_stays_forbidden(self):
        data=self.overlapping();data['grid'].grid[29,40]=-1
        self.assertFalse(prove_lateral_route(data,data['pose'],-1,.49)[0])

    def test_both_sides_of_free_body_are_available(self):
        data=scene()
        for sign in (-1,1):self.assertTrue(prove_lateral_route(data,data['pose'],sign,.49)[0])

    def test_release_cannot_be_changed_to_forward_or_reverse(self):
        data=self.overlapping()
        for delta in ((.1,0.),(-.1,0.),(.05,.05)):
            self.assertFalse(check_scene(data,data['pose'],delta,require_overlap=False,lateral_release=True)[0])

    def test_new_overlap_cannot_be_reclassified_between_segments(self):
        data=self.overlapping();ok,why,auth=prove_lateral_route(data,data['pose'],-1,.49)
        self.assertTrue(ok,why)
        data['points']=np.r_[data['points'],[[1.7,1.77]]]
        self.assertFalse(prove_lateral_route(data,data['pose'],-1,.49,auth)[0])

    def test_rotated_body_uses_its_own_lateral_axis(self):
        data=self.overlapping();angle=.7;c,s=math.cos(angle),math.sin(angle)
        data['points']=(data['points']-[2.,2.])@np.array([[c,s],[-s,c]])+[2.,2.]
        data['pose']=(2.,2.,angle)
        self.assertTrue(prove_lateral_route(data,data['pose'],-1,.49)[0])

    def test_short_separation_is_available_when_full_width_hits_opposite_wall(self):
        data=self.overlapping()
        data['points']=np.r_[data['points'],[[2.,1.40]]]
        self.assertFalse(prove_lateral_route(data,data['pose'],-1,.49)[0])
        choices,rejected=lateral_release_choices(data,data['pose'])
        self.assertTrue(choices,rejected)
        self.assertEqual(choices[0]['direction'],'right')
        self.assertEqual(choices[0]['distance_m'],.05)

    def test_short_separation_still_rejects_new_nearby_obstacle(self):
        data=self.overlapping()
        data['points']=np.r_[data['points'],[[2.,1.74]]]
        self.assertEqual(lateral_release_choices(data,data['pose'])[0],[])

    def test_target_is_bounded_by_current_body_width(self):
        data=scene()
        self.assertFalse(prove_lateral_route(data,data['pose'],1,.6)[0])

    def test_latest_logged_front_left_hits_can_separate_right_in_free_synthetic_scene(self):
        # Actual probe hit coordinates from window(6); surrounding map is synthetic.
        points=np.asarray([[.363,.205],[.372,.223],[.365,.216],[.361,.214],[.371,.235]])+[2.,2.]
        data=scene(points)
        choices,rejected=lateral_release_choices(data,data['pose'],max_distance=.10)
        self.assertTrue(choices,rejected)
        self.assertEqual(choices[0]['direction'],'right')
        self.assertLessEqual(choices[0]['distance_m'],.10)

    def test_pre_reverse_limit_does_not_extend_to_body_width(self):
        data=scene([(2.+.385-.036,2.)])
        self.assertTrue(lateral_release_choices(data,data['pose'])[0])
        self.assertEqual(lateral_release_choices(data,data['pose'],max_distance=.10)[0],[])


if __name__=='__main__':unittest.main()
