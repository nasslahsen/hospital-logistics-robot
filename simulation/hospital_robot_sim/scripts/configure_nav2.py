"""Nav2 settings of the robot, from the default file of nav2_bringup (Jazzy).

Values from the report: 0.70 x 0.70 m footprint, 1 m/s in corridors, 0.3 m/s in
care areas (speed filter), a_max = 0.3 m/s^2 (E1), pure pursuit with
L = 0.45 m, A* planner, two lidars (front and rear).

Run in Ubuntu:
  python3 configure_nav2.py /opt/ros/jazzy/share/nav2_bringup/params/nav2_params.yaml ../config/nav2_params.yaml
"""
import sys
import yaml

src, dst = sys.argv[1], sys.argv[2]
P = yaml.safe_load(open(src))


def p(node):
    return P[node]['ros__parameters']


EMPREINTE = '[[0.36, 0.36], [0.36, -0.36], [-0.36, -0.36], [-0.36, 0.36]]'
DEPART = (27.55, 24.85, -1.5708)

# AMCL: front lidar, known start
# Wheel odometry is reliable on a flat floor (low noise), more beams and more
# updates: run 7 showed a sideways drift of 1.26 m with the default values
p('amcl').update(alpha1=0.05, alpha2=0.05, alpha3=0.05, alpha4=0.05, max_beams=90,
                 max_particles=2000, min_particles=500, update_min_d=0.15, update_min_a=0.15,
                 laser_likelihood_max_dist=0.5, z_hit=0.9, z_rand=0.1, resample_interval=1,
                 recovery_alpha_fast=0.0, recovery_alpha_slow=0.0)
p('amcl').update(base_frame_id='base_footprint', scan_topic='scan_avant', laser_max_range=10.0,
                 set_initial_pose=True,
                 initial_pose={'x': DEPART[0], 'y': DEPART[1], 'z': 0.0, 'yaw': DEPART[2]})
# Long time limits: the simulation runs at ~0.25 x real time (sensors rendered on the processor)
p('bt_navigator').update(robot_base_frame='base_footprint', default_server_timeout=5000,
                         wait_for_service_timeout=5000, action_server_result_timeout=900.0)

# Controller: Regulated Pure Pursuit (same law as path_tracking.m), L = 0.45 m
c = p('controller_server')
c.update(controller_frequency=20.0, enable_stamped_cmd_vel=False, speed_limit_topic='speed_limit',
         controller_plugins=['FollowPath'])
c['FollowPath'] = {
    'plugin': 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
    'desired_linear_vel': 1.0, 'lookahead_dist': 0.45, 'min_lookahead_dist': 0.45, 'max_lookahead_dist': 1.2,
    'lookahead_time': 1.0, 'rotate_to_heading_angular_vel': 0.6, 'transform_tolerance': 0.2,
    'use_velocity_scaled_lookahead_dist': True, 'min_approach_linear_velocity': 0.05,
    'approach_velocity_scaling_dist': 1.0, 'use_collision_detection': True,
    'max_allowed_time_to_collision_up_to_carrot': 1.0, 'use_regulated_linear_velocity_scaling': True,
    'use_cost_regulated_linear_velocity_scaling': False, 'regulated_linear_scaling_min_radius': 0.9,
    # E1 in bends and on arrival: speed zones of the mask (generate_world.py);
    # regulation by curvature at R_min = 3.4 m blocked the robot at doors (runs 16, 17)
    'regulated_linear_scaling_min_speed': 0.25, 'use_fixed_curvature_lookahead': False,
    'use_rotate_to_heading': True, 'allow_reversing': False, 'rotate_to_heading_min_angle': 0.785,
    'max_angular_accel': 1.5, 'max_robot_pose_search_dist': 10.0, 'interpolate_curvature_after_goal': False,
}
# Waiting for a person (person_guard.py): 15 s at most, without Nav2 giving up or trying a manoeuvre
c['failure_tolerance'] = 30.0
c['progress_checker']['movement_time_allowance'] = 40.0
c['general_goal_checker'].update(xy_goal_tolerance=0.10, yaw_goal_tolerance=0.30)


def couches_obstacles(cm):
    src = {'max_obstacle_height': 2.0, 'clearing': True, 'marking': True, 'data_type': 'LaserScan',
           'raytrace_max_range': 9.5, 'obstacle_max_range': 9.0}
    cm['obstacle_layer'] = {'plugin': 'nav2_costmap_2d::ObstacleLayer', 'enabled': True,
                            'observation_sources': 'scan_avant scan_arriere',
                            'scan_avant': {'topic': '/scan_avant', **src},
                            'scan_arriere': {'topic': '/scan_arriere', **src}}
    cm['inflation_layer'] = {'plugin': 'nav2_costmap_2d::InflationLayer', 'cost_scaling_factor': 4.0,
                             'inflation_radius': 0.75}


loc = P['local_costmap']['local_costmap']['ros__parameters']
loc.update(robot_base_frame='base_footprint', width=5, height=5, resolution=0.05, footprint=EMPREINTE,
           plugins=['obstacle_layer', 'inflation_layer'])
loc.pop('robot_radius', None)
loc.pop('voxel_layer', None)
couches_obstacles(loc)

glo = P['global_costmap']['global_costmap']['ros__parameters']
glo.update(robot_base_frame='base_footprint', resolution=0.1, footprint=EMPREINTE, track_unknown_space=False,
           plugins=['static_layer', 'obstacle_layer', 'inflation_layer'])
glo.pop('robot_radius', None)
couches_obstacles(glo)
# Speed filter in the LOCAL costmap (same process as the controller).
# The filter only publishes the limit when it changes: starting in a care area,
# the only message (30 %) left before the controller had subscribed and was
# lost (runs 13 and 14 at 1 m/s in a care area). In the local costmap, it
# is activated after the controller has subscribed.
loc['filters'] = ['speed_filter']
loc['speed_filter'] = {'plugin': 'nav2_costmap_2d::SpeedFilter', 'enabled': True,
                       'filter_info_topic': '/costmap_filter_info', 'speed_limit_topic': '/speed_limit'}

# Planner: A* on the grid (Smac 2D, more robust than NavFn near walls)
p('planner_server')['GridBased'] = {'plugin': 'nav2_smac_planner::SmacPlanner2D', 'tolerance': 0.3,
                                    'downsample_costmap': False, 'allow_unknown': False,
                                    'max_iterations': 1000000, 'max_planning_time': 5.0,
                                    'cost_travel_multiplier': 2.0, 'use_final_approach_orientation': False,
                                    'smoother': {'max_iterations': 1000, 'w_smooth': 0.3, 'w_data': 0.2,
                                                 'tolerance': 1.0e-10}}

# Velocity smoother: requirement E1 (0.3 m/s^2) in normal driving
# The smoother counts in real time and the simulation runs at 0.35 x real time
# (generate_world.py, RTF): 0.15 m/s^2 in simulated time, so that the norm with the
# lateral part in bends (0.20 at most) stays under 0.3 m/s^2 (E1). With 0.20, a
# slowdown of Gazebo (0.23 x for 0.4 s in run 24) gave 0.31 m/s^2.
RTF = float(sys.argv[3]) if len(sys.argv) > 3 else 0.35   # same value as the loaded world (generate_world.py)
A_LIN = 0.12   # run 27: 0.33 m/s^2 at the start with 0.15 (Gazebo slowed down); 0.12 keeps a 20 % margin
p('velocity_smoother').update(max_velocity=[1.0, 0.0, 1.0], min_velocity=[0.0, 0.0, -1.0],
                              max_accel=[A_LIN * RTF, 0.0, 1.0 * RTF], max_decel=[-A_LIN * RTF, 0.0, -1.0 * RTF],
                              smoothing_frequency=20.0, enable_stamped_cmd_vel=False)

# Collision monitor: stop only, if a point enters the footprint + 10 cm
# (like the nanoScan3's protective field). No "approach" zone: placed after
# the smoother, it cut and gave back the speed at once in the 2 m corridors
# (run 8: 21 alerts and peaks of 4.8 m/s^2). Pure pursuit already slows down
# by itself in front of an obstacle (use_collision_detection).
m = p('collision_monitor')
for k in ('PolygonStop', 'PolygonSlow', 'FootprintApproach', 'scan', 'pointcloud', 'Approche'):
    m.pop(k, None)
m.update(base_frame_id='base_footprint', enable_stamped_cmd_vel=False, cmd_vel_in_topic='cmd_vel_garde',
         polygons=['ZoneArret'], observation_sources=['scan_avant', 'scan_arriere'])
# Stop zone 4 cm from the footprint (0.36 m): at 10 cm, the corner of a wall entered it
# in the laboratory bend and also blocked the manoeuvres to get out (run 16).
m['ZoneArret'] = {'type': 'polygon', 'points': '[[0.40, 0.40], [0.40, -0.40], [-0.40, -0.40], [-0.40, 0.40]]',
                  'action_type': 'stop', 'min_points': 4, 'visualize': True, 'polygon_pub_topic': 'zone_arret',
                  'enabled': True}
for s in ('scan_avant', 'scan_arriere'):
    m[s] = {'type': 'scan', 'topic': '/' + s, 'min_height': 0.05, 'max_height': 2.0, 'enabled': True}

p('behavior_server').update(robot_base_frame='base_footprint', enable_stamped_cmd_vel=False)
if 'docking_server' in P:
    p('docking_server')['enable_stamped_cmd_vel'] = False


# Everything in simulated time
def temps_simule(d):
    if isinstance(d, dict):
        if 'ros__parameters' in d:
            d['ros__parameters']['use_sim_time'] = True
        for val in d.values():
            temps_simule(val)


temps_simule(P)
yaml.safe_dump(P, open(dst, 'w'), sort_keys=False, allow_unicode=True)
print('wrote', dst)
