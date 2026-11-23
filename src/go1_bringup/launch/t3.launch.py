"""T3: CPU RL policy -> /lowcmd_bare -> Safety Block -> /lowcmd."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    rl_share = FindPackageShare('go1_rl_controller')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('model_path', default_value=PathJoinSubstitution([
            rl_share, 'models', 'policy.onnx'])),
        DeclareLaunchArgument('deploy_config_path', default_value=PathJoinSubstitution([
            rl_share, 'config', 'deploy.yaml'])),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('go1_safety'), 'launch', 'safety.launch.py'])),
            launch_arguments={'use_sim_time': LaunchConfiguration('use_sim_time')}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                rl_share, 'launch', 'controller.launch.py'])),
            launch_arguments={
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'model_path': LaunchConfiguration('model_path'),
                'deploy_config_path': LaunchConfiguration('deploy_config_path'),
            }.items(),
        ),
    ])
