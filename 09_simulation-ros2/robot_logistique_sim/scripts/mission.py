#!/usr/bin/env python3
"""Mission salle d'accouchement -> laboratoire avec Nav2, journal et film.

Devant la porte battante du laboratoire, le robot s'arrete, deplie son bras
(option du rapport), pousse le battant, passe en avancant lentement pendant que
le bras tient la porte, replie le bras et finit la mission avec Nav2.

Ecrit dans le dossier donne (defaut ~/mission_sortie) :
  journal.csv   t, pose vraie (Gazebo), vitesses mesurees et commandees,
                distance mini lue par les lidars, limite de vitesse active
  plan.csv      chemin global de Nav2 (A*) au depart
  film.mp4      camera de suivi (12 images/s de temps simule)
  bilan.txt     duree, issue de la mission
Colonnes ajoutees au journal : q_lacet, q_epaule, q_coude, q_poignet (rad,
consignes du bras), porte (rad, angle du battant), phase.
"""
import csv, math, signal, sys, threading, time
from pathlib import Path

import rclpy
import rclpy.executors
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from sensor_msgs.msg import LaserScan, Image
from nav2_msgs.msg import SpeedLimit
from std_msgs.msg import Float64
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

DEPART = (27.55, 24.85, -1.5708)
ARRIVEE = (40.05, 2.15, -1.5708)
S_SORTIE = 1.1                    # apres la porte, tout droit : le battant finit a y = 5,3 m [m]

# ---- Porte et bras (memes valeurs que generer_monde.py et robot.urdf.xacro)
PORTE_Y, CHARNIERE_X, BATTANT_E = 6.5, 39.42, 0.04
R_APPUI, R_FIN = 0.73, 1.02    # appui de la pince sur le battant, depuis la charniere [m] : debut, fin du passage
Z_APPUI = 1.32                 # hauteur de la plaque de poussee [m]
DEVANT_PORTE = (40.0, 7.11, -1.5708)   # centre du robot a 0,20 m du battant ferme
Y_FACE = PORTE_Y + BATTANT_E / 2       # face du battant ferme, cote robot
LIDAR_AVANT = (0.31, 0.31, math.pi / 4)   # lidar avant dans le repere du robot (robot.urdf.xacro)
L1 = L2 = 0.48                 # segments du bras
L_PINCE = 0.14
EPAULE = (0.14, 0.272, 1.455)  # epaule gauche dans le repere du robot (base_footprint)
REPLIE = (math.pi, 0.41, 2.64, 2.165)   # coude vers l'arriere, pince relevee devant l'epaule
ARTICULATIONS = ('lacet', 'epaule', 'coude', 'poignet')


def mgi(px, py, pz):
    """Modele geometrique inverse : pince horizontale, bout des doigts en (px, py, pz)
    dans le repere du robot. Coude au-dessus ; tangage positif vers le bas."""
    dx, dy = px - EPAULE[0], py - EPAULE[1]
    q1 = math.atan2(dy, dx)
    rho = math.hypot(dx, dy) - L_PINCE
    h = pz - EPAULE[2]
    d = min(math.hypot(rho, h), L1 + L2 - 1e-3)
    c3 = (d * d - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    q3 = math.acos(max(-1.0, min(1.0, c3)))
    q2 = math.atan2(-h, rho) - math.atan2(L2 * math.sin(q3), L1 + L2 * math.cos(q3))
    return (q1, q2, q3, -(q2 + q3)), math.hypot(rho, h)


def point_appui(theta, recul=0.0, r=R_APPUI):
    """Point de la face du battant (cote robot) a r de la charniere, battant ouvert de theta."""
    ux, uy = math.cos(theta), -math.sin(theta)
    nx, ny = math.sin(theta), math.cos(theta)        # normale vers le robot
    e = BATTANT_E / 2 + recul
    return CHARNIERE_X + r * ux + e * nx, PORTE_Y + r * uy + e * ny


def vers_robot(x, y, rob):
    """Point du monde -> repere du robot (rob = x, y, lacet)."""
    c, s = math.cos(rob[2]), math.sin(rob[2])
    dx, dy = x - rob[0], y - rob[1]
    return c * dx + s * dy, -s * dx + c * dy


def pose(nav, x, y, yaw, dernier=False):
    # dernier=True : horodatage 0 = "derniere transformation connue" (evite le
    # decalage entre l'horloge murale et le temps simule)
    p = PoseStamped()
    p.header.frame_id = 'map'
    if not dernier:
        p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x, p.pose.position.y = x, y
    p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return p


class Journal(Node):
    def __init__(self, sortie, filmer):
        super().__init__('journal_mission', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.sortie = sortie
        self.etat = dict(x=math.nan, y=math.nan, yaw=math.nan, v=0.0, w=0.0, v_cmd=0.0, w_cmd=0.0,
                         d_avant=math.nan, d_arriere=math.nan, limite=0.0,
                         x_amcl=math.nan, y_amcl=math.nan, yaw_amcl=math.nan,
                         ox=0.0, oy=0.0, oyaw=0.0)
        self.scan_avant = None
        self.plan = None
        self.attendre_plan = True
        self.lignes = []
        self.q = list(REPLIE)
        self.porte = 0.0
        self.phase = 'navigation'
        self.pub_q = [self.create_publisher(Float64, f'/bras/{n}', 10) for n in ARTICULATIONS]
        self.pub_porte = self.create_publisher(Float64, '/porte/angle', 10)
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_cmd_garde = self.create_publisher(Twist, '/cmd_vel_smoothed', 10)   # par la garde et le moniteur
        self.actif = False
        self.create_subscription(Odometry, '/verite_terrain', self.cb_verite, 20)
        self.create_subscription(Odometry, '/odom', self.cb_odom, 20)
        self.create_subscription(Twist, '/cmd_vel', self.cb_cmd, 20)
        self.create_subscription(LaserScan, '/scan_avant', lambda m: self.cb_scan(m, 'd_avant'), qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan_arriere', lambda m: self.cb_scan(m, 'd_arriere'), qos_profile_sensor_data)
        self.create_subscription(SpeedLimit, '/speed_limit', self.cb_limite, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.cb_amcl, 10)
        self.create_subscription(NavPath, '/plan', self.cb_plan, 10)
        self.create_subscription(OccupancyGrid, '/local_costmap/costmap', self.cb_carte, 1)
        self.video = None
        if filmer:
            self.create_subscription(Image, '/camera_suivi/image', self.cb_image, qos_profile_sensor_data)
        self.create_timer(0.05, self.echantillon)

    def t(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def cb_verite(self, m):
        q = m.pose.pose.orientation
        self.etat.update(x=m.pose.pose.position.x, y=m.pose.pose.position.y,
                         yaw=math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))

    def cb_odom(self, m):
        q = m.pose.pose.orientation
        self.etat.update(v=m.twist.twist.linear.x, w=m.twist.twist.angular.z,
                         ox=m.pose.pose.position.x, oy=m.pose.pose.position.y,
                         oyaw=math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))

    def cb_cmd(self, m):
        self.etat.update(v_cmd=m.linear.x, w_cmd=m.angular.z)

    def cb_scan(self, m, cle):
        r = [d for d in m.ranges if m.range_min < d < m.range_max]
        self.etat[cle] = min(r) if r else math.inf
        if cle == 'd_avant':
            self.scan_avant = m

    def cb_amcl(self, m):
        q = m.pose.pose.orientation
        self.etat.update(x_amcl=m.pose.pose.position.x, y_amcl=m.pose.pose.position.y,
                         yaw_amcl=math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))

    def cb_limite(self, m):
        self.etat['limite'] = m.speed_limit

    def cb_plan(self, m):
        # premier plan de chaque etape (vers la porte, puis vers le laboratoire)
        if self.attendre_plan and self.actif and m.poses:
            self.plan = (self.plan or []) + [(p.pose.position.x, p.pose.position.y) for p in m.poses]
            self.attendre_plan = False

    def cb_image(self, m):
        if not self.actif:
            return
        import numpy as np, cv2
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
        if self.video is None:
            self.video = cv2.VideoWriter(str(self.sortie / 'film.mp4'), cv2.VideoWriter_fourcc(*'mp4v'), 10,
                                         (m.width, m.height))
        self.video.write(cv2.cvtColor(img, cv2.COLOR_RGB2BGR))

    def cb_carte(self, m):
        self.carte_locale = m

    def sauver_carte_locale(self):
        """Diagnostic : carte de couts locale (PNG) avec la position du robot."""
        m = getattr(self, 'carte_locale', None)
        if m is None:
            return
        import numpy as np, cv2
        g = np.array(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
        img = np.where(g < 0, 128, 255 - g * 255 // 100).astype(np.uint8)
        img = cv2.cvtColor(np.flipud(img), cv2.COLOR_GRAY2BGR)
        r, o = m.info.resolution, m.info.origin.position
        i = int((self.etat['x'] - o.x) / r); j = m.info.height - 1 - int((self.etat['y'] - o.y) / r)
        cv2.circle(img, (i, j), 3, (0, 0, 255), -1)
        cv2.imwrite(str(self.sortie / 'carte_locale.png'), cv2.resize(img, None, fx=6, fy=6, interpolation=cv2.INTER_NEAREST))

    def commander(self, q=None, porte=None):
        if q is not None:
            self.q = list(q)
        if porte is not None:
            self.porte = porte
        for pub, v in zip(self.pub_q, self.q):
            pub.publish(Float64(data=float(v)))
        self.pub_porte.publish(Float64(data=float(self.porte)))

    def echantillon(self):
        if self.actif:
            self.lignes.append([self.t()] + [self.etat[k] for k in
                               ('x', 'y', 'yaw', 'v', 'w', 'v_cmd', 'w_cmd', 'd_avant', 'd_arriere', 'limite', 'x_amcl', 'y_amcl')]
                               + list(self.q) + [self.porte, self.phase])

    def ecrire(self):
        with open(self.sortie / 'journal.csv', 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t', 'x', 'y', 'yaw', 'v', 'w', 'v_cmd', 'w_cmd', 'd_avant', 'd_arriere', 'limite', 'x_amcl', 'y_amcl',
                        'q_lacet', 'q_epaule', 'q_coude', 'q_poignet', 'porte', 'phase'])
            w.writerows(self.lignes)
        if self.plan:
            with open(self.sortie / 'plan.csv', 'w', newline='') as f:
                w = csv.writer(f); w.writerow(['x', 'y']); w.writerows(self.plan)
        if self.video is not None:
            self.video.release()


def attendre_sim(journal, duree, chaque=None):
    """Attend `duree` secondes de temps simule ; appelle chaque(f), f de 0 a 1, a ~20 Hz."""
    t0 = journal.t()
    while True:
        f = min(1.0, (journal.t() - t0) / duree)
        if chaque:
            chaque(f)
        if f >= 1.0:
            return
        time.sleep(0.03)


def lisse(f):
    return 0.5 - 0.5 * math.cos(math.pi * f)       # depart et arrivee sans a-coup


def deplier(a, b, f):
    """Bras entre la position repliee a (f = 0) et la pose b (f = 1). Le lacet tourne avec le bras
    encore replie, puis l'epaule et le coude s'ouvrent : le bras garde au moins 2 cm avec le buste,
    les murs et le battant (calcul sur des capsules, a la pose nominale)."""
    part = lambda u, v: lisse(max(0.0, min(1.0, (f - u) / (v - u))))
    k = (part(0.0, 0.79), part(0.0, 0.62), part(0.31, 1.0), part(0.31, 1.0))
    return [x + (y - x) * g for x, y, g in zip(a, b, k)]


def mesure_porte(scan):
    """Distance et cap du robot par rapport au battant ferme, lus par le lidar avant :
    droite x = c0 + c1 y ajustee sur les points devant le robot (repere du robot).
    Rend (y du robot, cap du robot) dans le repere de la carte, ou None."""
    if scan is None:
        return None
    pts = []
    for i, r in enumerate(scan.ranges):
        if not (scan.range_min < r < scan.range_max):
            continue
        a = scan.angle_min + i * scan.angle_increment + LIDAR_AVANT[2]
        xb, yb = LIDAR_AVANT[0] + r * math.cos(a), LIDAR_AVANT[1] + r * math.sin(a)
        if 0.36 < xb < 1.5 and abs(yb) < 0.5:
            pts.append((xb, yb))
    for _ in range(2):                       # deux passes : on ecarte les points hors de la droite
        if len(pts) < 15:
            return None
        n = len(pts); sy = sum(p[1] for p in pts); sx = sum(p[0] for p in pts)
        syy = sum(p[1] ** 2 for p in pts); sxy = sum(p[0] * p[1] for p in pts)
        c1 = (n * sxy - sx * sy) / (n * syy - sy ** 2); c0 = (sx - c1 * sy) / n
        pts = [p for p in pts if abs(p[0] - c0 - c1 * p[1]) < 0.03]
    d = math.atan(c1)
    return Y_FACE + c0 * math.cos(d), -math.pi / 2 + d


def compose(a, b):
    """Pose a puis deplacement b (x, y, cap)."""
    c, s_ = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s_ * b[1], a[1] + s_ * b[0] + c * b[1], a[2] + b[2])


def ecart(a, b):
    """Deplacement b vu depuis a."""
    c, s_ = math.cos(a[2]), math.sin(a[2]); dx, dy = b[0] - a[0], b[1] - a[1]
    return (c * dx + s_ * dy, -s_ * dx + c * dy, b[2] - a[2])


def ouvrir_porte(journal):
    """Sequence du bras devant la porte, sur la pose estimee par le robot lui-meme :
    distance et cap par le lidar avant (le battant ferme fait un plan), position
    laterale par AMCL, puis odometrie pendant le passage (1,2 m). La pose vraie de
    Gazebo ne sert qu'a mesurer l'erreur de cette estimation."""
    vraie = lambda: (journal.etat['x'], journal.etat['y'], journal.etat['yaw'])
    odo = lambda: (journal.etat['ox'], journal.etat['oy'], journal.etat['oyaw'])
    fix = {}
    def rob():
        return compose(fix['pose'], ecart(fix['odo'], odo()))
    stats = {'err_max': 0.0}
    def suivre_erreur():
        e = rob(); v = vraie()
        stats['err_max'] = max(stats['err_max'], math.hypot(e[0] - v[0], e[1] - v[1]))
    def cible(theta, recul=0.0, rb=None, r=R_APPUI):
        x, y = point_appui(theta, recul, r)
        px, py = vers_robot(x, y, rb or rob())
        return mgi(px, py, Z_APPUI)

    arret = Twist()
    # Nav2 s'arrete a 0,10 m pres : recalage lent sur la distance voulue au battant
    # (le bras n'atteint la porte ouverte a 30 deg qu'a 0,20 m)
    journal.phase = 'recalage devant la porte'
    t_rec = journal.t()
    for _ in range(600):
        mp = mesure_porte(journal.scan_avant)
        if mp is None:
            time.sleep(0.03)
            continue
        y_l, yaw_l = mp
        av = -((y_l - DEVANT_PORTE[1]) * math.sin(yaw_l))   # ecart restant, compte vers l'avant
        if abs(av) < 0.015:
            break
        cmd = Twist()
        # depart progressif sur 1 s et gain doux : pas d'a-coup pour la charge
        cmd.linear.x = max(-0.04, min(0.04, 0.4 * av)) * lisse(min(1.0, (journal.t() - t_rec) / 1.0))
        cmd.angular.z = -1.5 * math.atan2(math.sin(yaw_l - DEVANT_PORTE[2]), math.cos(yaw_l - DEVANT_PORTE[2]))
        journal.pub_cmd.publish(cmd)
        time.sleep(0.03)
    for _ in range(5):
        journal.pub_cmd.publish(arret)
        time.sleep(0.05)
    # pose de reference : moyenne de 5 balayages a l'arret, x par AMCL
    mesures, dernier = [], None
    while len(mesures) < 5:
        if journal.scan_avant is not dernier:
            dernier = journal.scan_avant
            mp = mesure_porte(dernier)
            if mp:
                mesures.append(mp)
        time.sleep(0.02)
    fix['pose'] = (journal.etat['x_amcl'], sum(m[0] for m in mesures) / 5, sum(m[1] for m in mesures) / 5)
    fix['odo'] = odo()
    v = vraie()
    stats['fix'] = (fix['pose'][0] - v[0], fix['pose'][1] - v[1],
                    math.atan2(math.sin(fix['pose'][2] - v[2]), math.cos(fix['pose'][2] - v[2])))
    journal.phase = 'bras : deploiement'
    q_pre, _ = cible(0.0, recul=0.06)
    attendre_sim(journal, 5.0, lambda f: journal.commander(deplier(REPLIE, q_pre, f)))
    journal.phase = 'bras : appui sur la porte'
    attendre_sim(journal, 1.5, lambda f: journal.commander(cible(0.0, recul=0.06 * (1 - lisse(f)))[0]))
    journal.phase = 'bras : ouverture de la porte'
    TH1 = math.radians(30)
    attendre_sim(journal, 4.0, lambda f: journal.commander(cible(TH1 * lisse(f))[0], TH1 * lisse(f)))
    # Le robot avance a 0,1 m/s pendant que le bras pousse le battant jusqu'a 85 deg
    journal.phase = 'passage de la porte'
    p0 = rob(); x0, y0 = p0[0], p0[1]
    t_pas = journal.t()
    TH2, S_OUV, S_FIN = math.radians(85), 0.7, 1.2
    portee = 0.0
    while True:
        pr = rob(); suivre_erreur()
        s = math.hypot(pr[0] - x0, pr[1] - y0)
        if s >= S_FIN:
            break
        theta = TH1 + (TH2 - TH1) * lisse(min(1.0, s / S_OUV))
        # la pince glisse vers le bord du battant : le bras reste devant le buste. Le glissement
        # commence a 0,5 m, apres l'ouverture : avant (essai 30), il s'ajoutait a l'ouverture et
        # demandait 0,98 m de portee avec 5 cm d'erreur de localisation, pour un bras de 0,96 m
        q, d = cible(theta, r=R_APPUI + (R_FIN - R_APPUI) * lisse(max(0.0, min(1.0, (s - 0.5) / 0.5))))
        portee = max(portee, d)
        journal.commander(q, theta)
        cmd = Twist()
        # 0,1 m/s, atteint en 1,5 s, puis freinage sur les 0,25 derniers metres
        # (essai 22 : 0,5 m/s^2 au depart et a l'arret avec une consigne en marche)
        cmd.linear.x = 0.10 * lisse(min(1.0, (journal.t() - t_pas) / 1.5)) \
            * max(0.15, min(1.0, (S_FIN - s) / 0.25))
        cmd.angular.z = -1.5 * math.atan2(math.sin(pr[2] - DEVANT_PORTE[2]),
                                          math.cos(pr[2] - DEVANT_PORTE[2]))
        journal.pub_cmd.publish(cmd)
        time.sleep(0.03)
    for _ in range(5):
        journal.pub_cmd.publish(arret)
        time.sleep(0.05)
    journal.phase = 'bras : repli'
    rb = rob()
    q_fin, _ = cible(TH2, rb=rb, r=R_FIN)
    q_lache, _ = cible(TH2, recul=0.10, rb=rb, r=R_FIN)
    attendre_sim(journal, 1.0, lambda f: journal.commander(
        [a + (b - a) * lisse(f) for a, b in zip(q_fin, q_lache)]))
    attendre_sim(journal, 5.0, lambda f: journal.commander(deplier(REPLIE, q_lache, 1.0 - f)))
    # tout droit jusqu'a ce que le battant soit derriere : Nav2 tournait de 15 a 20 degres a cote de lui,
    # et avec 11 cm d'erreur de localisation un coin du robot en etait a 7 cm (essai 34, bloque)
    journal.phase = 'sortie de la porte'
    ps, t_s = rob(), journal.t()
    while journal.t() - t_s < 20.0:
        pr = rob()
        s = math.hypot(pr[0] - ps[0], pr[1] - ps[1])
        if s >= S_SORTIE:
            break
        cmd = Twist()
        cmd.linear.x = 0.20 * lisse(min(1.0, (journal.t() - t_s) / 2.0)) * max(0.15, min(1.0, (S_SORTIE - s) / 0.4))
        cmd.angular.z = -1.5 * math.atan2(math.sin(pr[2] - DEVANT_PORTE[2]), math.cos(pr[2] - DEVANT_PORTE[2]))
        journal.pub_cmd_garde.publish(cmd)
        time.sleep(0.03)
    for _ in range(5):
        journal.pub_cmd_garde.publish(arret)
        time.sleep(0.05)
    journal.phase = 'navigation'
    stats['portee'] = portee
    return stats


def main():
    sortie = Path(sys.argv[1] if len(sys.argv) > 1 else Path.home() / 'mission_sortie')
    filmer = '--sans-film' not in sys.argv
    sortie.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    nav = BasicNavigator()
    nav.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
    journal = Journal(sortie, filmer)
    # le journal tourne dans son propre fil : il ne rate plus d'echantillons
    # pendant que le navigateur attend ses actions
    ex = rclpy.executors.SingleThreadedExecutor()
    ex.add_node(journal)
    threading.Thread(target=ex.spin, daemon=True).start()
    # AMCL recoit deja la pose de depart par ses parametres (set_initial_pose) :
    # on attend seulement que la navigation soit active.
    nav.waitUntilNav2Active(localizer='robot_localization')
    nav.setInitialPose(pose(nav, *DEPART, dernier=True))
    time.sleep(4.0)

    # arret par "timeout" (SIGTERM) : on garde quand meme le journal
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    journal.actif = True
    t0 = journal.t()
    issue = 'interrompue'
    porte_info = ''
    try:
        journal.commander(REPLIE, 0.0)
        nav.goToPose(pose(nav, *DEVANT_PORTE))
        while not nav.isTaskComplete():
            journal.commander()
            time.sleep(0.05)
        if nav.getResult() != TaskResult.SUCCEEDED:
            raise RuntimeError('arret devant la porte manque')
        e = journal.etat
        porte_info = (f'devant la porte : ({e["x"]:.2f} ; {e["y"]:.2f}), ecart '
                      f'{math.hypot(e["x"] - DEVANT_PORTE[0], e["y"] - DEVANT_PORTE[1]):.2f} m\n')
        t_porte = journal.t()
        st = ouvrir_porte(journal)
        fx = st['fix']
        porte_info += (f'sequence de la porte : {journal.t() - t_porte:.1f} s, '
                       f'portee maxi utilisee {st["portee"]:.2f} m sur {L1 + L2:.2f} m\n'
                       f'pose estimee devant la porte (lidar + AMCL) - vraie : dx {fx[0]:+.3f} m, '
                       f'dy {fx[1]:+.3f} m, dcap {math.degrees(fx[2]):+.2f} deg\n'
                       f'erreur max de la pose estimee pendant le passage : {st["err_max"]:.3f} m\n')
        # les positions successives du battant restent marquees dans les cartes de couts
        # (essai 21 : "collision ahead" juste apres la porte) : on les efface, le lidar
        # remarque aussitot ce qui est vraiment la
        nav.clearAllCostmaps()
        time.sleep(1.0)
        journal.attendre_plan = True
        nav.goToPose(pose(nav, *ARRIVEE))
        while not nav.isTaskComplete():
            journal.commander()
            time.sleep(0.05)
        if nav.getResult() != TaskResult.SUCCEEDED:
            journal.sauver_carte_locale()
        # le journal continue 8 s (4 s simulees) : arret complet du robot apres le but
        time.sleep(8.0)
        issue = {TaskResult.SUCCEEDED: 'reussie', TaskResult.CANCELED: 'annulee',
                 TaskResult.FAILED: 'echouee'}.get(nav.getResult(), 'inconnue')
        # le groom referme la porte derriere le robot
        journal.phase = 'fermeture de la porte'
        p0 = journal.porte
        attendre_sim(journal, 3.0, lambda f: journal.commander(porte=p0 * (1 - lisse(f))))
        journal.phase = 'arrivee'
        time.sleep(2.0)
    except RuntimeError as err:
        issue = f'echouee ({err})'

    except KeyboardInterrupt:
        pass
    journal.actif = False
    duree = journal.t() - t0
    journal.ecrire()
    (sortie / 'bilan.txt').write_text(f'mission {issue}\nduree (temps simule) {duree:.1f} s\n'
                                      f'echantillons {len(journal.lignes)}\n' + porte_info, encoding='utf-8')
    print(f'Mission {issue} en {duree:.1f} s ; sorties dans {sortie}')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
