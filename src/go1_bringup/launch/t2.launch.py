"""T2: Safety Block: /lowcmd_bare -> /lowcmd (пакет go1_safety)."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),

        # 1. Заглушка — проверка связи с симулятором (T1)
        Node(
            package='go1_bringup',
            executable='stub_node',
            name='t2_stub',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'task': 'T2',
                'expect_topics': ['/lowstate'],
            }],
        ),

        # 2. Safety Block (T2)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare('go1_safety'),
                    'launch',
                    'safety.launch.py',
                ])
            ),
            launch_arguments={
                'use_sim_time': use_sim_time,
            }.items(),
        ),
    ])
