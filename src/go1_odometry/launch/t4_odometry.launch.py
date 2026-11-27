"""Participant T4 only: no simulator or motion-command publisher."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, EmitEvent
from launch.events import Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('go1_odometry')
    sim = LaunchConfiguration('use_sim_time')
    config = PathJoinSubstitution([share, 'config', 'sensors.yaml'])
    sensor = Node(package='go1_odometry', executable='sensor_node', name='go1_sensor_odometry',
                  output='screen', parameters=[config, {'use_sim_time': sim,
                  'model_path': PathJoinSubstitution([share, 'models', 'go1_kinematics.urdf'])}])
    lidar = Node(package='go1_odometry', executable='lidar_node', name='go1_lidar_odometry',
                 output='screen', parameters=[config, {'use_sim_time': sim}])
    ekf = Node(package='go1_odometry', executable='inekf_node', name='go1_t4_ekf',
               output='screen', parameters=[PathJoinSubstitution([share, 'config', 'ekf.yaml']),
               {'use_sim_time': sim}])
    output = Node(package='go1_odometry', executable='output_node', name='go1_odometry_output',
                  output='screen', parameters=[{'use_sim_time': sim,
                  'planar_output': ParameterValue(LaunchConfiguration('planar_output'), value_type=bool),
                  'planar_z': ParameterValue(LaunchConfiguration('planar_z'), value_type=float)}])
    nodes = [sensor, lidar, ekf, output]
    handlers = [RegisterEventHandler(OnProcessExit(target_action=n,
                on_exit=[EmitEvent(event=Shutdown(reason='T4 component exited'))])) for n in nodes]
    return LaunchDescription([DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('planar_output', default_value='false'),
        DeclareLaunchArgument('planar_z', default_value='0.0'), *handlers, *nodes])
