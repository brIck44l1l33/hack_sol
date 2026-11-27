"""Reports must distinguish partial observation from a completed mission."""
import importlib.util
from pathlib import Path
import unittest
ROOT=Path(__file__).resolve().parents[1]
def module(name):
    spec=importlib.util.spec_from_file_location(name,ROOT/'diagnostics'/f'{name}.py')
    m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m
RunMetrics=module('run_metrics').RunMetrics
compare=module('compare_runs').compare

class ReportTests(unittest.TestCase):
    def test_attaching_during_navigation_is_not_a_complete_run(self):
        m=RunMetrics();m.status({'busy':True,'state':'exploring_branch'},10.)
        m.status({'busy':False,'state':'succeeded'},20.)
        self.assertFalse(m.result()['full_mission_observed']);self.assertIsNone(m.result()['mission_elapsed_sim_s'])
    def test_complete_run_keeps_profile_goal_and_elapsed_sim_time(self):
        m=RunMetrics();m.status({'busy':False,'state':'idle'},2.)
        m.status({'busy':True,'state':'final_goal','controller_profile':'mppi','final_goal':[1.,2.,0.]},3.)
        m.status({'busy':False,'state':'succeeded'},8.)
        r=m.result();self.assertTrue(r['full_mission_observed']);self.assertEqual(r['mission_elapsed_sim_s'],5.)
        self.assertEqual(r['controller_profile'],'mppi');self.assertEqual(r['final_goal'],[1.,2.,0.])
    def test_stop_count_is_physical_and_does_not_count_initial_wait(self):
        m=RunMetrics();m.busy=True
        for i in range(10):m.motion(i*.1,0.,0.,0.)
        self.assertEqual(m.stop_count,0)
        for i in range(10,20):m.motion(i*.1,(i-9)*.01,0.,0.)
        for i in range(20,40):m.motion(i*.1,.1,0.,0.)
        self.assertEqual(m.stop_count,1)
    def test_partial_contact_coverage_never_becomes_zero_full_body_collisions(self):
        m=RunMetrics();m.busy=True;m.contacts('/go1_contacts/FL',[(0.,0.,1.),(1.,0.,0.)])
        self.assertEqual(m.result()['foot_side_contact_samples'],1)
        self.assertIsNone(m.result()['whole_robot_collision_count'])

    def test_attaching_while_stationary_records_duration_even_without_a_stop_transition(self):
        m=RunMetrics();m.busy=True
        for i in range(20):m.motion(10.+i*.1,1.,1.,0.)
        r=m.result();self.assertEqual(r['physical_stops_over_0_5_sim_s'],0)
        self.assertAlmostEqual(r['stationary_observed_sim_s'],1.9)
    def test_compare_flags_geometry_mismatch_and_partial_recording(self):
        result=compare([{'configuration_hashes':{'nav2.yaml':'a'}},{'configuration_hashes':{'nav2.yaml':'b'}}])
        self.assertTrue(any('geometry' in x for x in result['comparison_limits']))
        self.assertTrue(any('incomplete' in x for x in result['comparison_limits']))
