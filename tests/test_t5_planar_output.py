"""Output projection wiring. Uses launch doubles, not an installed ROS runtime."""
import ast
import importlib.util
from pathlib import Path
import sys
from types import ModuleType,SimpleNamespace as S
import unittest
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[1]
class Ref:
    def __init__(self,name):self.name=name
class Value:
    def __init__(self,value,value_type):self.value=value;self.value_type=value_type
    def resolve(self,context):
        value=context[self.value.name]
        return value.lower()=='true' if self.value_type is bool else self.value_type(value)


def load_launch(relative):
    names=['launch','launch.actions','launch.events','launch.event_handlers','launch.substitutions',
           'launch.launch_description_sources','launch_ros','launch_ros.actions',
           'launch_ros.substitutions','launch_ros.parameter_descriptions']
    mods={n:ModuleType(n) for n in names}
    mods['launch'].LaunchDescription=lambda actions:S(actions=actions)
    mods['launch.actions'].DeclareLaunchArgument=lambda name,default_value=None,**kw:S(kind='arg',name=name,default=default_value)
    for key in ('RegisterEventHandler','EmitEvent','SetEnvironmentVariable'):
        setattr(mods['launch.actions'],key,lambda *a,**kw:S(kind='event',args=a,kwargs=kw))
    mods['launch.actions'].IncludeLaunchDescription=lambda source,launch_arguments:S(kind='include',source=source,arguments=dict(launch_arguments))
    mods['launch.events'].Shutdown=lambda **kw:S(**kw)
    mods['launch.event_handlers'].OnProcessExit=lambda **kw:S(**kw)
    mods['launch.substitutions'].LaunchConfiguration=Ref
    mods['launch.substitutions'].PathJoinSubstitution=lambda values:S(parts=values)
    mods['launch.substitutions'].PythonExpression=lambda values:S(expression=values)
    mods['launch.launch_description_sources'].PythonLaunchDescriptionSource=lambda path:path
    mods['launch_ros.actions'].Node=lambda **kw:S(kind='node',**kw)
    mods['launch_ros.substitutions'].FindPackageShare=lambda name:name
    mods['launch_ros.parameter_descriptions'].ParameterValue=Value
    spec=importlib.util.spec_from_file_location('planar_launch_test',ROOT/relative)
    module=importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules,mods):spec.loader.exec_module(module);return module.generate_launch_description()


class PlanarWiring(unittest.TestCase):
    def test_t4_default_is_3d_and_only_output_has_switch(self):
        launch=load_launch('src/go1_odometry/launch/t4_odometry.launch.py')
        defaults={a.name:a.default for a in launch.actions if a.kind=='arg'}
        self.assertEqual(defaults['planar_output'],'false');self.assertEqual(defaults['planar_z'],'0.0')
        nodes=[a for a in launch.actions if a.kind=='node']
        self.assertEqual(len(nodes),4)
        for n in nodes:
            values=n.parameters[-1]
            if n.executable=='output_node':self.assertFalse(values['planar_output'].resolve(defaults))
            else:self.assertNotIn('planar_output',values)

    def test_t5_explicitly_enables_projection_without_changing_slam(self):
        launch=load_launch('src/go1_navigation/launch/t5_navigation.launch.py')
        includes=[a for a in launch.actions if a.kind=='include']
        odom=next(a for a in includes if 't4_odometry.launch.py' in a.source.parts)
        self.assertEqual(odom.arguments['planar_output'],'true');self.assertEqual(odom.arguments['planar_z'],'0.0')
        for a in includes:
            if a is not odom:self.assertNotIn('planar_output',a.arguments)

    def test_launch_types_keep_bool_and_height_as_ros_numeric_values(self):
        launch=load_launch('src/go1_odometry/launch/t4_odometry.launch.py')
        out=next(a for a in launch.actions if a.kind=='node' and a.executable=='output_node')
        values=out.parameters[-1];context={'planar_output':'true','planar_z':'0.31'}
        self.assertIs(values['planar_output'].value_type,bool)
        self.assertIs(values['planar_z'].value_type,float)
        self.assertTrue(values['planar_output'].resolve(context));self.assertEqual(values['planar_z'].resolve(context),.31)

    def test_tf_is_formed_after_projection_from_published_message(self):
        text=(ROOT/'src/go1_odometry/src/output_node.cpp').read_text()
        self.assertLess(text.index('projectPlanarOutput(m,'),text.index('odometryTransform(m,transform)'))
        self.assertLess(text.index('odometryTransform(m,transform)'),text.index('pub_->publish(m)'))
        self.assertNotIn('translation.z=p.z',text)
        self.assertIn('declare_parameter("planar_output",false)',text)
        self.assertEqual(text.count('create_publisher<nav_msgs::msg::Odometry>("/odom"'),1)
        self.assertEqual(text.count('make_unique<tf2_ros::TransformBroadcaster>'),1)

    def test_raw_filter_does_not_subscribe_to_flattened_odometry(self):
        for name in ('inekf_node.cpp','sensor_node.cpp','lidar_node.cpp'):
            text=(ROOT/'src/go1_odometry/src'/name).read_text()
            self.assertNotIn('("/odom",',text)
        text=(ROOT/'src/go1_odometry/src/inekf_node.cpp').read_text()
        self.assertIn('"/t4/filtered"',text)
        self.assertNotIn('planar_output',text)


if __name__=='__main__':unittest.main()
