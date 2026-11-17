"""T3: RL-политика (go1_rl_controller) + Safety Block (go1_safety).

Сейчас — заглушка для проверки T1. Когда пакет будет готов, замените stub_node
на реальные узлы (пример закомментирован ниже) и добавьте "T3" в supported_tasks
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
            name='t3_stub',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'task': 'T3',
                'expect_topics': ['/lowstate', '/cmd_vel'],
            }],
        ),

        # Пример реального узла:
        # Node(
        #     package='<пакет>',
        #     executable='<узел>',
        #     output='screen',
        #     parameters=[{'use_sim_time': use_sim_time}],
        # ),
    ])
