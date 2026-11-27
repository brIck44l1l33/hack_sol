import ast
import importlib.util
import json
import sys
from pathlib import Path
from types import SimpleNamespace as S
import unittest
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[1]
def module(name):
    spec=importlib.util.spec_from_file_location(name,ROOT/'diagnostics'/f'{name}.py')
    m=importlib.util.module_from_spec(spec);sys.modules[name]=m;spec.loader.exec_module(m);return m

contacts=module('contact_observer');paths=module('path_history')


class ExternalObservationTests(unittest.TestCase):
    def test_named_floor_and_obstacle_contacts_are_separate_without_full_body_claim(self):
        h=contacts.ContactHistory()
        h.receive('/go1_contacts/RR',10.,'world',[
            {'collision1':'go1::RR_foot::collision','collision2':'ground_plane::link::collision','force_n':20.},
            {'collision1':'go1::RR_foot::collision','collision2':'course::wall_3::collision','force_n':5.}])
        r=h.result();self.assertEqual(len(r['collision_pairs']),2)
        self.assertEqual(len(r['other_or_unclassified_contact_events']),1)
        self.assertIn('wall_3',r['other_or_unclassified_contact_events'][0]['collision2'])
        self.assertIsNone(r['whole_robot_collision_count'])

    def test_missing_messages_are_not_reported_as_zero_collisions(self):
        r=contacts.ContactHistory().result();self.assertEqual(r['state'],'no_contact_messages')
        self.assertEqual(r['messages_by_topic'],{});self.assertIsNone(r['whole_robot_collision_count'])

    def test_empty_contact_messages_prove_stream_observation_not_all_robot_clearance(self):
        h=contacts.ContactHistory();h.receive('/go1_contacts/RR',10.,'',[])
        self.assertEqual(h.result()['messages_by_topic']['/go1_contacts/RR'],1)
        self.assertIsNone(h.result()['whole_robot_collision_count'])

    def test_repeated_contacts_are_bounded_samples_not_independent_collision_count(self):
        h=contacts.ContactHistory()
        for i in range(500):h.receive('/go1_contacts/RR',i*.11,'world',[{'collision1':'go1::foot','collision2':'box::wall'}])
        r=h.result();self.assertEqual(len(r['collision_pairs']),1)
        self.assertEqual(r['collision_pairs'][0]['samples'],500)
        self.assertEqual(len(r['other_or_unclassified_contact_events']),200)
        self.assertGreater(r['dropped_events'],0)

    def test_reader_uses_existing_image_and_new_external_container_without_mounts(self):
        console={'Id':'viewer','Config':{'Env':['ROS_DOMAIN_ID=228','RMW_IMPLEMENTATION=rmw_cyclonedds_cpp','CYCLONEDDS_URI=<CycloneDDS/>']},'HostConfig':{'NetworkMode':'host'}}
        command,code=contacts.container_command(console,{'Image':'sha256:existing-simulator'},30.,'go1-t5-contact-abc')
        self.assertEqual(command[:2],['docker','run']);self.assertIn('never',command)
        self.assertIn('sha256:existing-simulator',command);self.assertIn('ROS_DOMAIN_ID=228',command)
        self.assertNotIn('--mount',command);self.assertNotIn('--device',command)
        self.assertEqual(command[command.index('--user')+1],'ros')
        ast.parse(code,feature_version=(3,10))

    def test_invalid_domain_is_rejected_before_starting_any_reader(self):
        console={'Config':{'Env':['ROS_DOMAIN_ID=999']},'HostConfig':{}}
        with self.assertRaises(ValueError):contacts.container_command(console,{'Image':'x'},30.,'test')

    def test_cleanup_does_not_remove_an_unowned_container(self):
        observer=contacts.ContactObserver.__new__(contacts.ContactObserver)
        observer.name='owned-name';observer.process=None
        with patch.object(contacts.subprocess,'check_output',return_value=json.dumps([{'Config':{'Labels':{'go1.t5contact.owner':'other'}}}])),patch.object(contacts.subprocess,'run') as run:
            observer.close();run.assert_not_called()

    def test_path_history_records_shape_and_target_relative_to_robot(self):
        h=paths.PathHistory();h.receive(10.,'map',[(2.,2.,0.),(3.,2.,0.),(3.,1.,0.),(1.,1.,0.)],(2.,2.,0.))
        p=h.result()['snapshots'][0]
        self.assertEqual(p['target_body_xy_m'],[-1.,-1.])
        self.assertEqual(p['next_sample_body_xy_m'],[1.,0.])
        self.assertEqual(p['sampled_points'][-1],[1.,1.,0.])

    def test_path_history_is_bounded_and_keeps_endpoints(self):
        h=paths.PathHistory();points=[(i*.01,0.,0.) for i in range(1000)]
        for i in range(80):h.receive(i,'map',points)
        snapshots=h.result()['snapshots'];self.assertEqual(len(snapshots),60)
        self.assertEqual(len(snapshots[-1]['sampled_points']),256)
        self.assertEqual(snapshots[-1]['sampled_points'][0],list(points[0]))
        self.assertEqual(snapshots[-1]['sampled_points'][-1],list(points[-1]))

    def test_unavailable_robot_tf_still_preserves_the_path(self):
        h=paths.PathHistory();h.receive(10.,'map',[(0.,0.,0.),(1.,0.,0.)])
        self.assertIsNone(h.result()['snapshots'][0]['robot_pose_in_path_frame'])
        self.assertEqual(h.result()['state'],'recorded')
