"""Return follows recorded odometry, including bends, without obstacle admission."""
import math
import unittest
from go1_navigation.retreat_trail import RetreatTrail,retreat_velocity

class RetreatTrailTests(unittest.TestCase):
    def test_straight_return_is_backwards_in_body_frame(self):
        trail=RetreatTrail()
        for x in (0.,.1,.2,.3):trail.add((x,0.,0.))
        command,index=retreat_velocity(trail.reverse_path(),(.3,0.,0.),0)
        self.assertAlmostEqual(command[0],-.1);self.assertAlmostEqual(command[1],0.)
    def test_bend_is_followed_in_reverse_order_not_a_chord_to_start(self):
        path=[(1.,1.,math.pi/2),(1.,0.,0.),(0.,0.,0.)]
        command,index=retreat_velocity(path,(1.,1.,math.pi/2),0)
        self.assertAlmostEqual(command[0],-.1);self.assertAlmostEqual(command[1],0.)
        command,index=retreat_velocity(path,(1.,0.,0.),index)
        self.assertAlmostEqual(command[0],-.1);self.assertAlmostEqual(command[1],0.)
    def test_yaw_change_can_require_lateral_component(self):
        path=[(1.,0.,0.),(0.,0.,0.)]
        command,_=retreat_velocity(path,(1.,0.,math.pi/2),0)
        self.assertAlmostEqual(command[0],0.,places=6);self.assertGreater(command[1],0.)
        self.assertLessEqual(abs(command[2]),.2)
    def test_history_end_holds_position_instead_of_inventing_more_path(self):
        command,_=retreat_velocity([(1.,0.,0.),(0.,0.,0.)],(0.,0.,0.),0)
        self.assertEqual(command,(0.,0.,0.))
    def test_snapshot_is_frozen_and_storage_is_bounded(self):
        trail=RetreatTrail(limit=3)
        for x in (0.,.1,.2):trail.add((x,0.,0.))
        path=trail.reverse_path();trail.add((.3,0.,0.))
        self.assertEqual(path[0],(.2,0.,0.));self.assertEqual(len(trail.points),3)
    def test_insufficient_or_invalid_history_is_not_a_guessed_return(self):
        trail=RetreatTrail();self.assertIsNone(trail.reverse_path())
        trail.add((0.,0.,0.));trail.add((float('nan'),0.,0.))
        self.assertIsNone(trail.reverse_path());self.assertEqual(len(trail.points),1)

    def test_return_trims_undone_tail_before_a_new_forward_branch(self):
        trail=RetreatTrail()
        for x in (0.,.1,.2,.3):trail.add((x,0.,0.))
        trail.rewind((.15,0.,0.),1,4)
        self.assertEqual(trail.points,[(0.,0.,0.),(.1,0.,0.),(.15,0.,0.)])
        trail.add((.15,.1,math.pi/2))
        self.assertNotIn((.3,0.,0.),trail.reverse_path())
