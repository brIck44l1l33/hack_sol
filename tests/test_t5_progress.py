import unittest
from go1_navigation.progress import ProgressWatchdog


class ProgressTests(unittest.TestCase):
    def test_stationary_pose_times_out_even_with_repeated_callbacks(self):
        w=ProgressWatchdog(0.)
        for i in range(100):self.assertTrue(w.observe(0.,(0.,0.,0.)))
        self.assertTrue(w.observe(9.,(0.,0.,0.)))
        self.assertFalse(w.observe(10.1,(0.,0.,0.)))

    def test_translation_and_rotation_count_as_progress(self):
        w=ProgressWatchdog(0.);w.observe(0.,(0.,0.,0.))
        self.assertTrue(w.observe(9.,(.05,0.,0.)))
        self.assertTrue(w.observe(18.,(.05,0.,.2)))
        self.assertTrue(w.observe(27.,(.1,0.,.2)))

    def test_angle_wrap_does_not_count_as_large_turn(self):
        import math
        w=ProgressWatchdog(0.);w.observe(0.,(0.,0.,math.pi-.01))
        self.assertFalse(w.observe(11.,(0.,0.,-math.pi+.01)))

    def test_missing_tf_is_not_progress(self):
        w=ProgressWatchdog(0.)
        self.assertFalse(w.observe(11.,None))


class BlockageTests(unittest.TestCase):
    def test_persistent_stop_with_no_motion(self):
        from go1_navigation.progress import BlockageWatchdog
        w=BlockageWatchdog()
        self.assertFalse(w.observe(10.,(0.,0.,0.),10.))
        self.assertTrue(w.observe(12.,(0.,0.,0.),12.))

    def test_rotation_or_translation_resets_blockage(self):
        from go1_navigation.progress import BlockageWatchdog
        for pose in ((.03,0.,0.),(0.,0.,.11)):
            w=BlockageWatchdog();w.observe(10.,(0.,0.,0.),10.)
            self.assertFalse(w.observe(12.,pose,12.))

    def test_stale_stop_and_clock_reset_are_not_blockage(self):
        from go1_navigation.progress import BlockageWatchdog
        w=BlockageWatchdog();w.observe(10.,(0.,0.,0.),10.)
        self.assertFalse(w.observe(12.,(0.,0.,0.),10.))
        w.observe(15.,(0.,0.,0.),15.)
        self.assertFalse(w.observe(1.,(0.,0.,0.),1.))
