"""Reglages Nav2 du robot, a partir du fichier par defaut de nav2_bringup (Jazzy).

Valeurs du rapport : gabarit 0,70 x 0,70 m, 1 m/s en couloir, 0,3 m/s en zone
de soins (filtre de vitesse), a_max = 0,3 m/s^2 (E1), pure pursuit avec
L = 0,45 m, planificateur A*, deux lidars (avant et arriere).

Lancer dans Ubuntu :
  python3 regler_nav2.py /opt/ros/jazzy/share/nav2_bringup/params/nav2_params.yaml ../config/nav2_params.yaml
"""
import sys
import yaml

src, dst = sys.argv[1], sys.argv[2]
P = yaml.safe_load(open(src))


def p(node):
    return P[node]['ros__parameters']


EMPREINTE = '[[0.36, 0.36], [0.36, -0.36], [-0.36, -0.36], [-0.36, 0.36]]'
DEPART = (27.55, 24.85, -1.5708)

# AMCL : lidar avant, depart connu
# Odometrie des roues fiable sur sol plat (bruit faible), plus de faisceaux et de
# mises a jour : l'essai 7 a montre une derive laterale de 1,26 m avec les valeurs par defaut
p('amcl').update(alpha1=0.05, alpha2=0.05, alpha3=0.05, alpha4=0.05, max_beams=90,
                 max_particles=2000, min_particles=500, update_min_d=0.15, update_min_a=0.15,
                 laser_likelihood_max_dist=0.5, z_hit=0.9, z_rand=0.1, resample_interval=1,
                 recovery_alpha_fast=0.0, recovery_alpha_slow=0.0)
p('amcl').update(base_frame_id='base_footprint', scan_topic='scan_avant', laser_max_range=10.0,
                 set_initial_pose=True,
                 initial_pose={'x': DEPART[0], 'y': DEPART[1], 'z': 0.0, 'yaw': DEPART[2]})
# Delais longs : la simulation tourne a ~0,25 x temps reel (rendu des capteurs sur le processeur)
p('bt_navigator').update(robot_base_frame='base_footprint', default_server_timeout=5000,
                         wait_for_service_timeout=5000, action_server_result_timeout=900.0)

# Controleur : Regulated Pure Pursuit (meme loi que trajectoire.m), L = 0,45 m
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
    # E1 en virage et a l'arrivee : zones de vitesse du masque (generer_monde.py) ;
    # la regulation par courbure a R_min = 3,4 m bloquait le robot aux portes (essais 16, 17)
    'regulated_linear_scaling_min_speed': 0.25, 'use_fixed_curvature_lookahead': False,
    'use_rotate_to_heading': True, 'allow_reversing': False, 'rotate_to_heading_min_angle': 0.785,
    'max_angular_accel': 1.5, 'max_robot_pose_search_dist': 10.0, 'interpolate_curvature_after_goal': False,
}
# Attente devant une personne (garde_personne.py) : 15 s au plus, sans que Nav2 abandonne ou tente une manoeuvre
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
# Filtre de vitesse dans la carte LOCALE (meme processus que le controleur).
# Le filtre ne publie la limite que quand elle change : depart en zone de soins,
# la seule publication (30 %) partait avant que le controleur soit abonne et se
# perdait (essais 13 et 14 a 1 m/s en zone de soins). Dans la carte locale, il
# est active apres l'abonnement du controleur.
loc['filters'] = ['speed_filter']
loc['speed_filter'] = {'plugin': 'nav2_costmap_2d::SpeedFilter', 'enabled': True,
                       'filter_info_topic': '/costmap_filter_info', 'speed_limit_topic': '/speed_limit'}

# Planificateur : A* sur la grille (Smac 2D, plus robuste que NavFn pres des murs)
p('planner_server')['GridBased'] = {'plugin': 'nav2_smac_planner::SmacPlanner2D', 'tolerance': 0.3,
                                    'downsample_costmap': False, 'allow_unknown': False,
                                    'max_iterations': 1000000, 'max_planning_time': 5.0,
                                    'cost_travel_multiplier': 2.0, 'use_final_approach_orientation': False,
                                    'smoother': {'max_iterations': 1000, 'w_smooth': 0.3, 'w_data': 0.2,
                                                 'tolerance': 1.0e-10}}

# Lisseur de vitesse : exigence E1 (0,3 m/s^2) en marche normale
# Le lisseur compte en temps reel et la simulation tourne a 0,35 x temps reel
# (generer_monde.py, RTF) : 0,15 m/s^2 en temps simule, pour que la norme avec la
# laterale des virages (0,20 au plus) reste sous 0,3 m/s^2 (E1). Avec 0,20, un
# ralentissement de Gazebo (0,23 x pendant 0,4 s a l'essai 24) donnait 0,31 m/s^2.
RTF = float(sys.argv[3]) if len(sys.argv) > 3 else 0.35   # meme valeur que le monde charge (generer_monde.py)
A_LIN = 0.12   # essai 27 : 0,33 m/s^2 au depart avec 0,15 (Gazebo ralenti) ; 0,12 garde 20 % de marge
p('velocity_smoother').update(max_velocity=[1.0, 0.0, 1.0], min_velocity=[0.0, 0.0, -1.0],
                              max_accel=[A_LIN * RTF, 0.0, 1.0 * RTF], max_decel=[-A_LIN * RTF, 0.0, -1.0 * RTF],
                              smoothing_frequency=20.0, enable_stamped_cmd_vel=False)

# Moniteur de collision : arret seulement, si un point entre dans le gabarit + 10 cm
# (comme le champ de protection du nanoScan3). Pas de zone "approche" : placee apres
# le lisseur, elle coupait et rendait la vitesse d'un coup dans les couloirs de 2 m
# (essai 8 : 21 alertes et des pics de 4,8 m/s^2). Le pure pursuit ralentit deja
# seul devant un obstacle (use_collision_detection).
m = p('collision_monitor')
for k in ('PolygonStop', 'PolygonSlow', 'FootprintApproach', 'scan', 'pointcloud', 'Approche'):
    m.pop(k, None)
m.update(base_frame_id='base_footprint', enable_stamped_cmd_vel=False, cmd_vel_in_topic='cmd_vel_garde',
         polygons=['ZoneArret'], observation_sources=['scan_avant', 'scan_arriere'])
# Zone d'arret a 4 cm du gabarit (0,36 m) : a 10 cm, le coin d'un mur y entrait
# dans le virage du labo et bloquait aussi les manoeuvres de degagement (essai 16).
m['ZoneArret'] = {'type': 'polygon', 'points': '[[0.40, 0.40], [0.40, -0.40], [-0.40, -0.40], [-0.40, 0.40]]',
                  'action_type': 'stop', 'min_points': 4, 'visualize': True, 'polygon_pub_topic': 'zone_arret',
                  'enabled': True}
for s in ('scan_avant', 'scan_arriere'):
    m[s] = {'type': 'scan', 'topic': '/' + s, 'min_height': 0.05, 'max_height': 2.0, 'enabled': True}

p('behavior_server').update(robot_base_frame='base_footprint', enable_stamped_cmd_vel=False)
if 'docking_server' in P:
    p('docking_server')['enable_stamped_cmd_vel'] = False


# Tout en temps simule
def temps_simule(d):
    if isinstance(d, dict):
        if 'ros__parameters' in d:
            d['ros__parameters']['use_sim_time'] = True
        for val in d.values():
            temps_simule(val)


temps_simule(P)
yaml.safe_dump(P, open(dst, 'w'), sort_keys=False, allow_unicode=True)
print('ecrit', dst)
