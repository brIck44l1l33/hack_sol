"""Controller only; go1_bringup t3.launch.py also includes Safety Block."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('go1_rl_controller')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('model_path', default_value=PathJoinSubstitution([
            share, 'models', 'policy.onnx'])),
        DeclareLaunchArgument('deploy_config_path', default_value=PathJoinSubstitution([
            share, 'config', 'deploy.yaml'])),
        Node(
            package='go1_rl_controller', executable='controller_node',
            name='go1_rl_controller', output='screen',
            parameters=[PathJoinSubstitution([share, 'config', 'controller.yaml']), {
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'model_path': LaunchConfiguration('model_path'),
                'deploy_config_path': LaunchConfiguration('deploy_config_path'),
            }],
        ),
    ])
