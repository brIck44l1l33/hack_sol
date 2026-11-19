from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('go1_safety')
    use_sim_time = LaunchConfiguration('use_sim_time')
    model_path = PathJoinSubstitution([pkg, 'models', 'scene.xml'])
    pairs_path = PathJoinSubstitution([pkg, 'models', 't2_collision_pairs.csv'])
    config = PathJoinSubstitution([pkg, 'config', 'safety_params.yaml'])

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),

        Node(
            package='go1_safety',
            executable='safety_node',
            name='go1_safety',
            output='screen',
            parameters=[
                config,
                {
                    'use_sim_time': use_sim_time,
                    'model_xml_path': model_path,
                    'pairs_csv_path': pairs_path,
                },
            ],
        ),
    ])
