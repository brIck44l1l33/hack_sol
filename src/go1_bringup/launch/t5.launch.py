"""T5: unchanged T4 odometry + Nav2/SLAM/exploration + five-camera ArUco."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration,PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('use_sim_time',default_value='true'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('go1_navigation'),'launch','t5_navigation.launch.py'])),
            launch_arguments={'use_sim_time':LaunchConfiguration('use_sim_time')}.items())])
