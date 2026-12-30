"""Gazebo (Kenitra world) + robot + bridge + Nav2 + speed filter of the care areas.

ros2 launch hospital_robot_sim simulation.launch.py gui:=true rviz:=false
part:=sim  -> Gazebo, robot and bridge only; part:=nav -> Nav2 and filters only
(run_mission.sh starts Nav2 once odometry is there: the first
rendering of the sensors can take 1 to 2 min).
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

DEPART = (27.55, 24.85, -1.5708)   # delivery room (like path_tracking.m)


def generate_launch_description():
    pkg = get_package_share_directory('hospital_robot_sim')
    nav2 = get_package_share_directory('nav2_bringup')
    gz = get_package_share_directory('ros_gz_sim')
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    params = PythonExpression(["'" + os.path.join(pkg, 'config', '') + "' + '", LaunchConfiguration('params'), "'"])
    sim = {'use_sim_time': True}

    monde = LaunchConfiguration('world')
    gz_args = PythonExpression(["'-r ' + ('' if '", gui, "' == 'true' else '-s --headless-rendering ') + '",
                                os.path.join(pkg, 'worlds', ''), "' + '", monde, "'"])
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gz, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items())

    description = ParameterValue(Command(['xacro ', os.path.join(pkg, 'urdf', 'robot.urdf.xacro'),
                                           ' follow_camera:=', LaunchConfiguration('follow_camera'),
                                           ' radius_error:=', LaunchConfiguration('radius_error')]), value_type=str)
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': description, **sim}])
    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-topic', 'robot_description', '-name', 'hospital_robot',
                            '-x', str(DEPART[0]), '-y', str(DEPART[1]), '-z', '0.02', '-Y', str(DEPART[2])])
    pont = Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                parameters=[{'config_file': os.path.join(pkg, 'config', 'gz_ros_bridge.yaml'), **sim}])

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2, 'launch', 'bringup_launch.py')),
        launch_arguments={'map': os.path.join(pkg, 'maps', 'kenitra.yaml'), 'params_file': params,
                          'use_sim_time': 'true', 'autostart': 'true', 'use_composition': 'False'}.items())

    filtres = [
        Node(package='nav2_map_server', executable='map_server', name='filter_mask_server', output='screen',
             parameters=[{'yaml_filename': os.path.join(pkg, 'maps', 'speed_zones.yaml'),
                          'topic_name': '/speed_filter_mask', 'frame_id': 'map', **sim}]),
        Node(package='nav2_map_server', executable='costmap_filter_info_server', name='costmap_filter_info_server',
             output='screen',
             parameters=[{'type': 1, 'filter_info_topic': '/costmap_filter_info', 'mask_topic': '/speed_filter_mask',
                          'base': 0.0, 'multiplier': 1.0, **sim}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_filters',
             output='screen',
             parameters=[{'autostart': True, 'node_names': ['filter_mask_server', 'costmap_filter_info_server'], **sim}]),
    ]
    # Gentle stop and wait for a person, between the velocity smoother and the collision monitor
    garde = Node(package='hospital_robot_sim', executable='person_guard.py', output='screen', parameters=[sim])
    rviz_node = Node(package='rviz2', executable='rviz2', condition=IfCondition(rviz),
                     arguments=['-d', os.path.join(nav2, 'rviz', 'nav2_default_view.rviz')], parameters=[sim])

    partie = LaunchConfiguration('part')
    si = lambda *noms: IfCondition(PythonExpression(["'", partie, "' in ", str(list(noms))]))
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('part', default_value='all'),
        DeclareLaunchArgument('world', default_value='kenitra.sdf'),
        DeclareLaunchArgument('follow_camera', default_value='false'),
        DeclareLaunchArgument('radius_error', default_value='0.0'),
        DeclareLaunchArgument('params', default_value='nav2_params.yaml'),
        GroupAction([gazebo, rsp, spawn, pont], condition=si('all', 'sim')),
        TimerAction(period=8.0, actions=[navigation, *filtres, garde], condition=si('all')),
        GroupAction([navigation, *filtres, garde], condition=si('nav')),
        rviz_node,
    ])
