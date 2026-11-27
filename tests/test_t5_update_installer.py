import contextlib
import importlib.util
import io
import re
from pathlib import Path
import tempfile
import unittest
import yaml

ROOT=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('t5_update_installer',ROOT/'tools/install_recovery_update.py')
installer=importlib.util.module_from_spec(spec);spec.loader.exec_module(installer)


class UpdateInstallerTests(unittest.TestCase):
    def expect_wider_field(self,nav):
        for name in ('local_costmap','global_costmap'):
            inflation=nav[name][name]['ros__parameters']['inflation_layer']
            inflation['inflation_radius']=max(.65,inflation['inflation_radius'])
            inflation['cost_scaling_factor']=min(12.,inflation['cost_scaling_factor'])
        return nav

    def nav(self):
        text=(ROOT/'src/go1_navigation/config/nav2.yaml').read_text()
        text=text.replace('      - drive_on_heading\n','').replace('      drive_on_heading:\n        plugin: nav2_behaviors/DriveOnHeading\n','')
        return re.sub(r'cost_scaling_factor: [0-9.]+','cost_scaling_factor: 24.0',re.sub(r'inflation_radius: [0-9.]+','inflation_radius: 0.32',re.sub(r'footprint_padding: [0-9.]+','footprint_padding: 0.005',text)))

    def mission(self):
        text=(ROOT/'src/go1_navigation/config/mission.yaml').read_text()
        text=re.sub(r'(?m)^(    recovery_half_length_m:).*$',r'\1 0.385',text)
        text=re.sub(r'(?m)^(    recovery_half_width_m:).*$',r'\1 0.225',text)
        return re.sub(r'(?m)^(    recovery_attempts:).*$',r'\1 2',text).replace('recovery_max_total: 0','recovery_max_total: 8')

    def test_merge_broadens_soft_field_and_preserves_other_costmap_settings(self):
        original=yaml.safe_load(self.nav());updated=yaml.safe_load(installer.merge_nav(self.nav()))
        self.expect_wider_field(original['t5_nav'])
        b=updated['t5_nav']['behavior_server']['ros__parameters']
        self.assertEqual(b.pop('drive_on_heading'),{'plugin':'nav2_behaviors/DriveOnHeading'})
        b['behavior_plugins'].remove('drive_on_heading')
        self.assertEqual(updated,original)

    def test_mission_merge_preserves_body_dimensions_and_user_settings(self):
        original=yaml.safe_load(self.mission());updated=yaml.safe_load(installer.merge_mission(self.mission()))
        a=original['go1_t5_mission']['ros__parameters'];b=updated['go1_t5_mission']['ros__parameters']
        for key in installer.MISSION_PARAMETERS:
            self.assertEqual(b[key],yaml.safe_load(installer.MISSION_PARAMETERS[key]))
            b.pop(key,None);a.pop(key,None)
        self.assertEqual(updated,original)
        self.assertEqual(b['recovery_half_width_m'],.225)

    def test_upgrade_of_old_controller_adds_corner_plugin_and_broadens_soft_costs(self):
        # Remove only the additions from the release to emulate the previous schema.
        text=self.nav()
        import re
        text=re.sub(r'(?ms)^      corner_goal_checker:\n.*?(?=^      [A-Za-z_])','',text)
        text=re.sub(r'(?ms)^      CornerFollowPath:\n.*?(?=^  [A-Za-z_])','',text)
        text=text.replace('      - corner_goal_checker\n','').replace('      - CornerFollowPath\n','').replace('sim_time: 2.8','sim_time: 1.5')
        before=yaml.safe_load(text)['t5_nav'];after=yaml.safe_load(installer.merge_nav(text))['t5_nav']
        self.expect_wider_field(before)
        for section in ('local_costmap','global_costmap','collision_monitor'):
            self.assertEqual(before[section],after[section])
        ctrl=after['controller_server']['ros__parameters']
        self.assertIn('CornerFollowPath',ctrl['controller_plugins'])
        self.assertEqual(ctrl['FollowPath']['sim_time'],1.5)
        self.assertEqual(ctrl['corner_goal_checker']['yaw_goal_tolerance'],.12)

    def test_upgrade_disables_old_depth_sources_without_changing_envelopes(self):
        nav=yaml.safe_load(self.nav());old=nav['t5_nav']
        for name in ('local_costmap','global_costmap'):
            layer=old[name][name]['ros__parameters']['obstacle_layer']
            layer['observation_sources']='scan depth'
            layer['depth']={'topic':'/t5/obstacles','clearing':False}
            layer['scan'].pop('inf_is_valid',None)
        cm=old['collision_monitor']['ros__parameters']
        cm['observation_sources']=['scan','depth'];cm['depth']={'type':'pointcloud','topic':'/t5/obstacles'}
        updated=yaml.safe_load(installer.merge_nav(yaml.safe_dump(nav,sort_keys=False)))['t5_nav']
        for name in ('local_costmap','global_costmap'):
            params=updated[name][name]['ros__parameters'];before=old[name][name]['ros__parameters']
            self.assertEqual(params['footprint'],before['footprint'])
            self.assertEqual(params['footprint_padding'],before['footprint_padding'])
            self.assertEqual(params['inflation_layer']['inflation_radius'],.65)
            self.assertEqual(params['inflation_layer']['cost_scaling_factor'],12.)
            self.assertEqual(params['obstacle_layer']['observation_sources'],'scan')
            self.assertNotIn('depth',params['obstacle_layer'])
            self.assertTrue(params['obstacle_layer']['scan']['inf_is_valid'])
        self.assertEqual(updated['collision_monitor']['ros__parameters']['StopZone'],cm['StopZone'])
        self.assertEqual(updated['collision_monitor']['ros__parameters']['observation_sources'],['scan'])
        mission=yaml.safe_load(self.mission())
        mission['go1_t5_perception']={'ros__parameters':{'use_sim_time':True}}
        guard=mission['go1_t5_command_guard']['ros__parameters']
        guard.update(require_depth=True,require_camera_health=True,use_depth_obstacles=True)
        updated=yaml.safe_load(installer.merge_mission(yaml.safe_dump(mission,sort_keys=False)))
        self.assertNotIn('go1_t5_perception',updated)
        for key in ('require_depth','require_camera_health','use_depth_obstacles'):
            self.assertFalse(updated['go1_t5_command_guard']['ros__parameters'][key])

    def test_docker_patch_is_idempotent_and_keeps_existing_layers(self):
        text=(ROOT/'docker/Dockerfile').read_text()
        self.assertEqual(installer.merge_docker(installer.merge_docker(text)),installer.merge_docker(text))
        self.assertIn('USER ros',installer.merge_docker(text))

    def test_pre_lattice_update_adds_both_spin_and_forward_behaviors(self):
        text=self.nav().replace('      - spin\n','').replace('      spin:\n        plugin: nav2_behaviors/Spin\n','')
        updated=yaml.safe_load(installer.merge_nav(text))['t5_nav']['behavior_server']['ros__parameters']
        self.assertEqual(updated['behavior_plugins'],['wait','backup','spin','drive_on_heading'])
        self.assertEqual(updated['spin']['plugin'],'nav2_behaviors/Spin')

    def test_merges_are_idempotent(self):
        for fn,text in ((installer.merge_nav,self.nav()),(installer.merge_mission,self.mission())):
            self.assertEqual(fn(fn(text)),fn(text))

    def test_invalid_config_fails_before_overwriting_code(self):
        with tempfile.TemporaryDirectory() as tmp:
            target=Path(tmp)/'target';payload=Path(tmp)/'payload'
            config=target/'src/go1_navigation/config';config.mkdir(parents=True)
            (config/'nav2.yaml').write_text(self.nav());(config/'mission.yaml').write_text('broken: true\n')
            with self.assertRaises(ValueError):installer.install(target,payload)
            self.assertEqual((config/'nav2.yaml').read_text(),self.nav())
            self.assertFalse((target/'docs').exists())

    def test_real_install_retains_t4_and_current_configs(self):
        with tempfile.TemporaryDirectory() as tmp:
            target=Path(tmp)/'target';payload=Path(tmp)/'payload'
            for root in (target,payload):
                for directory in ('src/go1_navigation/config','src/go1_odometry','diagnostics','tests','docs'):
                    (root/directory).mkdir(parents=True,exist_ok=True)
            (target/'src/go1_navigation/config/nav2.yaml').write_text(self.nav())
            (target/'src/go1_navigation/config/mission.yaml').write_text(self.mission())
            (target/'src/go1_odometry/untouched.cpp').write_text('frozen T4')
            (payload/'src/go1_odometry/untouched.cpp').write_text('must not copy')
            (payload/'src/go1_navigation/new.py').write_text('VERSION="0.1.31"\n')
            (payload/'docs/T5_CONFIRMED_STALL_0.1.31.md').write_text('new docs')
            (payload/'README.md').write_text('new readme')
            with contextlib.redirect_stdout(io.StringIO()):installer.install(target,payload)
            self.assertEqual((target/'src/go1_odometry/untouched.cpp').read_text(),'frozen T4')
            self.assertEqual((target/'src/go1_navigation/new.py').read_text(),'VERSION="0.1.31"\n')
            nav=yaml.safe_load((target/'src/go1_navigation/config/nav2.yaml').read_text())['t5_nav']
            local=nav['local_costmap']['local_costmap']['ros__parameters']
            self.assertEqual(local['footprint_padding'],.005)
            self.assertEqual(local['inflation_layer']['inflation_radius'],.65)
            mission=yaml.safe_load((target/'src/go1_navigation/config/mission.yaml').read_text())
            self.assertEqual(mission['go1_t5_mission']['ros__parameters']['recovery_attempts'],0)
            self.assertEqual(mission['go1_t5_mission']['ros__parameters']['recovery_half_width_m'],.225)

    def test_upgrade_keeps_already_broader_and_softer_user_field(self):
        nav=yaml.safe_load(self.nav())
        for name in ('local_costmap','global_costmap'):
            inflation=nav['t5_nav'][name][name]['ros__parameters']['inflation_layer']
            inflation.update(inflation_radius=1.2,cost_scaling_factor=3.)
        out=yaml.safe_load(installer.merge_nav(yaml.safe_dump(nav,sort_keys=False)))
        for name in ('local_costmap','global_costmap'):
            self.assertEqual(out['t5_nav'][name][name]['ros__parameters']['inflation_layer'],
                             nav['t5_nav'][name][name]['ros__parameters']['inflation_layer'])

    def test_invalid_inflation_fails_before_overwriting_code(self):
        for bad in ('nan','inf','0','-1'):
            with self.subTest(value=bad),tempfile.TemporaryDirectory() as tmp:
                target=Path(tmp)/'target';payload=Path(tmp)/'payload'
                config=target/'src/go1_navigation/config';config.mkdir(parents=True)
                nav=self.nav().replace('inflation_radius: 0.32','inflation_radius: '+bad)
                (config/'nav2.yaml').write_text(nav);(config/'mission.yaml').write_text(self.mission())
                with self.assertRaises(ValueError):installer.install(target,payload)
                self.assertEqual((config/'nav2.yaml').read_text(),nav)
                self.assertFalse((target/'docs').exists())

    def test_upgrade_from_038_reduces_soft_field_and_is_idempotent(self):
        old=self.nav().replace('inflation_radius: 0.32','inflation_radius: 0.85').replace(
            'cost_scaling_factor: 24.0','cost_scaling_factor: 5.0')
        upgraded=installer.merge_nav(old)
        self.assertEqual(upgraded,installer.merge_nav(upgraded))
        before=yaml.safe_load(old)['t5_nav'];after=yaml.safe_load(upgraded)['t5_nav']
        for name in ('local_costmap','global_costmap'):
            params=after[name][name]['ros__parameters']
            self.assertEqual(params['inflation_layer']['inflation_radius'],.65)
            self.assertEqual(params['inflation_layer']['cost_scaling_factor'],12.)
            self.assertEqual(params['footprint_padding'],before[name][name]['ros__parameters']['footprint_padding'])
        self.assertEqual(after['collision_monitor'],before['collision_monitor'])

    def test_legacy_upgrade_builds_narrow_monitor_from_users_actual_envelope(self):
        before=yaml.safe_load(self.nav());nav=before['t5_nav'];nav.pop('narrow_collision_monitor',None)
        cm=nav['collision_monitor']['ros__parameters'];cm['stop_pub_timeout']=1.
        cm['StopZone']['points']=[.375,.245,.375,-.245,-.375,-.245,-.375,.245]
        cm['SlowZone']['time_before_collision']=.2
        after=yaml.safe_load(installer.merge_nav(yaml.safe_dump(before,sort_keys=False)))['t5_nav']
        normal=after['collision_monitor']['ros__parameters'];tight=after['narrow_collision_monitor']['ros__parameters']
        self.assertEqual(normal['StopZone'],cm['StopZone'])
        self.assertEqual(tight['StopZone']['points'],cm['StopZone']['points'])
        self.assertEqual(tight['SlowZone']['time_before_collision'],.2)
        self.assertEqual(normal['stop_pub_timeout'],3600.)
