import math
import unittest
from types import SimpleNamespace as S
import numpy as np
from go1_navigation.stall_recovery import ConfirmedStandstill,EscapeCostmap,acceptable_escape_cost
from go1_navigation.checked_retreat import retreat_choices
from test_t5_checked_retreat import scene
from test_t5_frontiers import message


class ConfirmedStallTests(unittest.TestCase):
    def run_samples(self,pose,attempting=True,blocked=True,healthy=True):
        detector=ConfirmedStandstill();results=[]
        for k in range(41):
            t=k*.1;results.append(detector.observe(t,pose(t),attempting,blocked,healthy))
        return results

    def test_stationary_blocked_navigation_confirms_only_after_hold(self):
        result=self.run_samples(lambda t:(1.,1.,0.))
        self.assertFalse(any(result[:29]));self.assertTrue(any(result[30:]))

    def test_moving_slowly_along_path_does_not_authorize_recovery(self):
        for speed in (.005,.02,.2):
            self.assertFalse(any(self.run_samples(lambda t:(1.+t*speed,1.,0.))))

    def test_turning_in_place_is_progress_including_angle_wrap(self):
        for speed in (.01,.02):
            self.assertFalse(any(self.run_samples(lambda t:(1.,1.,math.atan2(math.sin(3.13+t*speed),math.cos(3.13+t*speed))))))

    def test_free_space_intentional_idle_and_stale_scene_never_confirm(self):
        for a,b,h in ((True,False,True),(False,True,True),(True,True,False)):
            self.assertFalse(any(self.run_samples(lambda t:(1.,1.,0.),a,b,h)))

    def test_small_odom_noise_is_not_mistaken_for_progress(self):
        self.assertTrue(any(self.run_samples(lambda t:(1.+.004*math.sin(t*17),1.+.004*math.cos(t*13),0.))))

    def test_clock_pause_reset_and_observation_gap_do_not_inherit_confirmation(self):
        detector=ConfirmedStandstill()
        for k in range(25):self.assertFalse(detector.observe(k*.1,(1.,1.,0.),True,True))
        self.assertFalse(detector.observe(5.,(1.,1.,0.),True,True))
        self.assertFalse(detector.observe(0.,(1.,1.,0.),True,True))
        for k in range(50):self.assertFalse(detector.observe(0.,(1.,1.,0.),True,True))


class NearestExitTests(unittest.TestCase):
    def test_nearest_clear_exit_wins_over_a_longer_better_clearance(self):
        data=scene([(2.40,1.75)])
        surface=S(at_map=lambda xy,s:max(0,80-int(math.dist(xy,(2.40,1.75))*100)))
        choices,rejected=retreat_choices(data,(3.,2.),nearest=True,surface=surface)
        self.assertTrue(choices,rejected);self.assertEqual(choices[0]['distance_m'],.05)
        self.assertTrue(all(v['clearance_gain_m']>=.005 and v['end_clearance_m']>=.02 for v in choices))

    def test_a_short_step_that_stays_in_same_high_cost_is_skipped(self):
        data=scene([(2.40,1.75)])
        surface=S(at_map=lambda xy,s:35 if xy[1]>=2.06 else 40)
        choices,rejected=retreat_choices(data,(3.,2.),nearest=True,surface=surface)
        self.assertTrue(choices,rejected);self.assertAlmostEqual(choices[0]['distance_m'],.075)
        self.assertEqual(choices[0]['direction'],'left')

    def test_open_space_does_not_invent_a_random_escape(self):
        choices,rejected=retreat_choices(scene(),(3.,2.),nearest=True,surface=S(at_map=lambda *args:0))
        self.assertFalse(choices);self.assertTrue(rejected)

    def test_higher_cost_unknown_and_inscribed_endpoints_are_refused(self):
        data=scene();start=(2.,2.);end=(2.,2.1)
        for after,why in ((41,'endpoint_cost_increases'),(99,'endpoint_in_inscribed_or_lethal_cost'),(None,'costmap_unknown_or_outside')):
            surface=S(at_map=lambda xy,s:40 if xy==start else after)
            self.assertEqual(acceptable_escape_cost(surface,data,start,end,.05,.05),(False,why))

    def test_map_cost_reader_transforms_odom_frame_and_preserves_unknown(self):
        grid=np.zeros((100,100),dtype=int);grid[20,20]=55;grid[21,20]=-1
        msg=message(grid,.1);msg.header=S(frame_id='odom',stamp=S(sec=10,nanosec=0))
        cost=EscapeCostmap(msg);data=scene();data['map_from_odom']=(1.,1.,0.)
        self.assertEqual(cost.at_map((3.05,3.05),data),55)
        self.assertIsNone(cost.at_map((3.05,3.15),data))
