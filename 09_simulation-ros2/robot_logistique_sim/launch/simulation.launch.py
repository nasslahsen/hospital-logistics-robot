"""Gazebo (monde de Kenitra) + robot + pont + Nav2 + filtre de vitesse des zones de soins.

ros2 launch robot_logistique_sim simulation.launch.py gui:=true rviz:=false
partie:=sim  -> Gazebo, robot et pont seulement ; partie:=nav -> Nav2 et filtres seulement
(lancer_mission.sh demarre Nav2 une fois l'odometrie disponible : le premier
rendu des capteurs peut prendre 1 a 2 min).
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

DEPART = (27.55, 24.85, -1.5708)   # salle d'accouchement (comme trajectoire.m)


def generate_launch_description():
    pkg = get_package_share_directory('robot_logistique_sim')
    nav2 = get_package_share_directory('nav2_bringup')
    gz = get_package_share_directory('ros_gz_sim')
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    params = PythonExpression(["'" + os.path.join(pkg, 'config', '') + "' + '", LaunchConfiguration('params'), "'"])
    sim = {'use_sim_time': True}

    monde = LaunchConfiguration('monde')
    gz_args = PythonExpression(["'-r ' + ('' if '", gui, "' == 'true' else '-s --headless-rendering ') + '",
                                os.path.join(pkg, 'worlds', ''), "' + '", monde, "'"])
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gz, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items())

    description = ParameterValue(Command(['xacro ', os.path.join(pkg, 'urdf', 'robot.urdf.xacro'),
                                           ' camera_suivi:=', LaunchConfiguration('camera'),
                                           ' erreur_rayon:=', LaunchConfiguration('erreur_rayon')]), value_type=str)
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': description, **sim}])
    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-topic', 'robot_description', '-name', 'robot_logistique',
                            '-x', str(DEPART[0]), '-y', str(DEPART[1]), '-z', '0.02', '-Y', str(DEPART[2])])
    pont = Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                parameters=[{'config_file': os.path.join(pkg, 'config', 'pont_gz_ros.yaml'), **sim}])

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2, 'launch', 'bringup_launch.py')),
        launch_arguments={'map': os.path.join(pkg, 'maps', 'kenitra.yaml'), 'params_file': params,
                          'use_sim_time': 'true', 'autostart': 'true', 'use_composition': 'False'}.items())

    filtres = [
        Node(package='nav2_map_server', executable='map_server', name='filter_mask_server', output='screen',
             parameters=[{'yaml_filename': os.path.join(pkg, 'maps', 'zones_vitesse.yaml'),
                          'topic_name': '/speed_filter_mask', 'frame_id': 'map', **sim}]),
        Node(package='nav2_map_server', executable='costmap_filter_info_server', name='costmap_filter_info_server',
             output='screen',
             parameters=[{'type': 1, 'filter_info_topic': '/costmap_filter_info', 'mask_topic': '/speed_filter_mask',
                          'base': 0.0, 'multiplier': 1.0, **sim}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_filtres',
             output='screen',
             parameters=[{'autostart': True, 'node_names': ['filter_mask_server', 'costmap_filter_info_server'], **sim}]),
    ]
    # Arret doux et attente devant une personne, entre le lisseur de vitesse et le moniteur de collision
    garde = Node(package='robot_logistique_sim', executable='garde_personne.py', output='screen', parameters=[sim])
    rviz_node = Node(package='rviz2', executable='rviz2', condition=IfCondition(rviz),
                     arguments=['-d', os.path.join(nav2, 'rviz', 'nav2_default_view.rviz')], parameters=[sim])

    partie = LaunchConfiguration('partie')
    si = lambda *noms: IfCondition(PythonExpression(["'", partie, "' in ", str(list(noms))]))
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('partie', default_value='tout'),
        DeclareLaunchArgument('monde', default_value='kenitra.sdf'),
        DeclareLaunchArgument('camera', default_value='false'),
        DeclareLaunchArgument('erreur_rayon', default_value='0.0'),
        DeclareLaunchArgument('params', default_value='nav2_params.yaml'),
        GroupAction([gazebo, rsp, spawn, pont], condition=si('tout', 'sim')),
        TimerAction(period=8.0, actions=[navigation, *filtres, garde], condition=si('tout')),
        GroupAction([navigation, *filtres, garde], condition=si('nav')),
        rviz_node,
    ])
