"""Participant T5. No RViz and no synthetic goal publisher in this launch."""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,IncludeLaunchDescription,RegisterEventHandler,EmitEvent,SetEnvironmentVariable
from launch.events import Shutdown
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration,PathJoinSubstitution,PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    sim=LaunchConfiguration('use_sim_time');share=FindPackageShare('go1_navigation')
    params=PathJoinSubstitution([share,'config','nav2.yaml'])
    profile=LaunchConfiguration('controller_profile')
    overlay=PathJoinSubstitution([share,'config',PythonExpression(["'controller_' + '",profile,"' + '.yaml'"])])
    mission=PathJoinSubstitution([share,'config','mission.yaml'])
    def node(package,executable,name=None,config=None,remap=None,extra=None):
        return Node(package=package,executable=executable,name=name or executable,namespace=('/t5_nav' if package.startswith('nav2_') else '/'),output='screen',
                    parameters=(config if isinstance(config,list) else [config] if config else [])+[{'use_sim_time':sim},*(extra or [])],
                    remappings=remap or [])
    nodes=[
      node('go1_navigation','scan_self_filter','go1_t5_scan_self_filter',mission),
      node('go1_navigation','mission_manager','go1_t5_mission',mission,extra=[{'controller_profile':profile}]),
      node('go1_navigation','command_guard','go1_t5_command_guard',mission),
      node('go1_aruco','detector','go1_t5_aruco'),
      node('nav2_controller','controller_server',config=[params,overlay],remap=[('cmd_vel','/t5/cmd_nav')]),
      node('nav2_planner','planner_server',config=params,remap=[('plan','raw_plan')]),
      node('go1_navigation','turn_path_server','go1_t5_turn_path'),
      node('nav2_behaviors','behavior_server',config=params,remap=[('cmd_vel','/t5/cmd_nav')]),
      node('nav2_bt_navigator','bt_navigator',config=params,
           extra=[{
             'default_nav_to_pose_bt_xml':PathJoinSubstitution([share,'config','navigate.xml']),
             'default_nav_through_poses_bt_xml':PathJoinSubstitution([share,'config','navigate_through.xml'])}]),
      node('nav2_velocity_smoother','velocity_smoother',config=params,
           remap=[('cmd_vel','/t5/cmd_nav'),('cmd_vel_smoothed','/t5/cmd_smoothed')]),
      node('nav2_collision_monitor','collision_monitor',config=params),
      node('nav2_collision_monitor','collision_monitor','narrow_collision_monitor',config=params),
      node('nav2_lifecycle_manager','lifecycle_manager','lifecycle_manager_t5',extra=[{
          'autostart':True,'bond_timeout':10.,
          'node_names':['controller_server','planner_server','behavior_server','bt_navigator','velocity_smoother','collision_monitor','narrow_collision_monitor']}]),
    ]
    handlers=[RegisterEventHandler(OnProcessExit(target_action=n,on_exit=[EmitEvent(event=Shutdown(reason='T5 component exited'))])) for n in nodes]
    odom=IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([
        FindPackageShare('go1_odometry'),'launch','t4_odometry.launch.py'])),
        launch_arguments={'use_sim_time':sim,'planar_output':'true','planar_z':'0.0'}.items())
    slam=IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([
        FindPackageShare('slam_toolbox'),'launch','online_async_launch.py'])),
        launch_arguments={'use_sim_time':sim,'slam_params_file':PathJoinSubstitution([share,'config','slam.yaml']),
                          'autostart':'true','use_lifecycle_manager':'false'}.items())
    return LaunchDescription([DeclareLaunchArgument('use_sim_time',default_value='true'),
        DeclareLaunchArgument('controller_profile',default_value=os.environ.get('GO1_T5_CONTROLLER_PROFILE','dwb'),choices=['mppi','dwb']),
        SetEnvironmentVariable('OPENBLAS_NUM_THREADS','1'),SetEnvironmentVariable('OMP_NUM_THREADS','1'),
        *handlers,odom,slam,*nodes])
