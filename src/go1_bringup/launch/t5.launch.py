"""T5: Nav2 + SLAM (go1_navigation) + одометрия (go1_odometry) + ArUco (go1_aruco).

Сейчас — заглушка для проверки T1. Когда пакет будет готов, замените stub_node
на реальные узлы (пример закомментирован ниже) и добавьте "T5" в supported_tasks
в /entrypoint.sh ping.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),

        Node(
            package='go1_bringup',
            executable='stub_node',
            name='t5_stub',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'task': 'T5',
                'expect_topics': ['/imu/data', '/scan', '/camera/image_raw', '/camera_left/image_raw'],
            }],
        ),
        Node(
            package='go1_aruco',
            executable='detector_node',
            name='aruco_detector',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        ),
        # Пример реального узла:
        # Node(
        #     package='<пакет>',
        #     executable='<узел>',
        #     output='screen',
        #     parameters=[{'use_sim_time': use_sim_time}],
        # ),
    ])
