#!/usr/bin/env python3
"""Garde devant les personnes : arret doux et attente, entre le lisseur de vitesse et le moniteur de collision.

  velocity_smoother -> cmd_vel_smoothed -> garde_personne -> cmd_vel_garde -> collision_monitor -> cmd_vel

Pourquoi (resultats/campagne_personne/avant, 1 reussite sur 15) : sans elle, le robot roulait jusqu'a la
zone d'arret a 5 cm, freinait a 2 m/s^2, puis pivotait devant la personne pour la contourner.

1. Un point vu par un lidar et absent de la carte des murs est un obstacle inconnu.
2. S'il est dans la bande que le robot va balayer (le chemin de Nav2, sur une longueur qui grandit avec la
   vitesse), le robot s'arrete avec la deceleration juste suffisante et ne tourne plus.
3. La bande est alors figee : le robot repart quand elle est libre depuis ATTENTE_LIBRE, meme si Nav2 a deja
   trouve un detour. La personne passe d'abord.
4. Un obstacle qui n'a pas bouge apres ATTENTE_MAX est pris pour un objet pose : Nav2 le contourne.

Le noeud n'utilise que les capteurs, la carte et AMCL. Le moniteur de collision reste derriere, inchange.
Limite : une personne collee a un mur (moins de MASQUE_MUR) n'est vue que par le moniteur de collision.
"""
import math

import numpy as np

DEMI = 0.35                       # demi-gabarit du robot [m]
MARGE_LAT = 0.12                  # marge de chaque cote de la bande [m]
T_REACTION = 0.30                 # balayage a 10 Hz, transformation, commande [s]
A_DOUX, A_FREIN = 0.20, 0.95      # deceleration douce ; frein seul, a plat, couple -10 % (distance_arret.m) [m/s^2]
A_REPRISE = 0.12                  # comme le lisseur de vitesse [m/s^2]
GARDE = 0.30                      # distance visee entre le robot arrete et la personne [m]
PORTEE_MIN = 1.80                 # la bande ne descend pas sous cette longueur [m]
ATTENTE_LIBRE, ATTENTE_MAX = 1.0, 15.0
MASQUE_MUR = 0.25                 # un point a moins de 0,25 m d'un mur de la carte est un mur (AMCL : 0,25 m au pire) [m]
PORTE = (38.3, 41.5, 5.2, 6.8)    # battant du laboratoire et son balayage : traite par mission.py
POINTS_MIN = 3


def longueur_bande(v):
    """Longueur surveillee devant le robot : reaction, freinage doux, puis distance gardee."""
    return max(PORTEE_MIN, v * T_REACTION + v * v / (2 * A_DOUX) + GARDE)


def deceleration(v, libre, reaction=T_REACTION):
    """Deceleration pour s'arreter a GARDE de l'obstacle, entre A_DOUX et A_FREIN."""
    reste = libre - GARDE - v * reaction
    return A_FREIN if reste <= 0 else min(A_FREIN, max(A_DOUX, v * v / (2 * reste)))


def bande(chemin, x, y, yaw, longueur):
    """Portion du chemin devant le robot, tous les 5 cm environ ; tout droit s'il n'y a pas de chemin."""
    if chemin is not None and len(chemin) > 1:
        i = int(np.argmin(np.hypot(chemin[:, 0] - x, chemin[:, 1] - y)))
        if math.hypot(chemin[i, 0] - x, chemin[i, 1] - y) < 0.8:
            reste = np.vstack([[x, y], chemin[i + 1:]])
            s = np.concatenate([[0], np.cumsum(np.hypot(*np.diff(reste, axis=0).T))])
            u = np.arange(0, min(longueur + DEMI, s[-1]) + 1e-9, 0.05)
            return np.column_stack([np.interp(u, s, reste[:, 0]), np.interp(u, s, reste[:, 1])]), u
    u = np.arange(0, longueur + DEMI, 0.05)
    return np.column_stack([x + u * math.cos(yaw), y + u * math.sin(yaw)]), u


def distance_libre(points, axe, u):
    """Distance entre l'avant du robot et le premier obstacle dans la bande (inf si elle est libre)."""
    if len(points) < POINTS_MIN:
        return math.inf
    d = np.hypot(points[:, None, 0] - axe[None, :, 0], points[:, None, 1] - axe[None, :, 1])
    k = d.argmin(axis=1)
    dedans = d[np.arange(len(points)), k] < DEMI + MARGE_LAT
    return math.inf if dedans.sum() < POINTS_MIN else float(max(0.0, np.sort(u[k[dedans]])[POINTS_MIN - 1] - DEMI))


class Garde:
    """La decision, sans ROS : balayages et chemin en entree, vitesse permise en sortie."""

    def __init__(self):
        self.arret, self.vitesse_max, self.frein = None, math.inf, A_DOUX
        self.libre_depuis = self.debut = None

    def voir(self, t, points, chemin, pose, v):
        """Nouveau balayage : `points` inconnus de la carte, dans le repere de la carte. Rend les points a oublier."""
        axe, u = bande(chemin, *pose, longueur_bande(v)) if self.arret is None else self.arret
        libre = distance_libre(points, axe, u)
        if self.arret is None:
            if math.isinf(libre):
                return None
            self.arret, self.debut, self.libre_depuis = (axe, u), t, None
            self.vitesse_max, self.frein = min(self.vitesse_max, v), deceleration(v, libre)
            return None
        if math.isinf(libre):
            self.libre_depuis = t if self.libre_depuis is None else self.libre_depuis
            if t - self.libre_depuis >= ATTENTE_LIBRE:
                self.arret = None
            return None
        self.libre_depuis = None
        if t - self.debut > ATTENTE_MAX:
            self.arret = None
            return points
        # la personne s'approche encore : on freine plus fort s'il le faut (libre part de l'endroit de la decision)
        parcouru = math.hypot(pose[0] - axe[0][0], pose[1] - axe[0][1])
        self.frein = max(self.frein, deceleration(self.vitesse_max, libre - parcouru, 0.05)) if self.vitesse_max > 0.05 else self.frein
        return None

    def filtrer(self, dt, v, w):
        """Commande permise : la meme courbure, moins vite. A l'arret, aucune rotation."""
        if self.arret is not None:
            self.vitesse_max = max(0.0, min(self.vitesse_max, 1.2) - self.frein * dt)
        elif self.vitesse_max < 1.2:
            self.vitesse_max += A_REPRISE * dt
        k = min(1.0, self.vitesse_max / max(abs(v), 0.30 * min(1.0, abs(w)), 1e-6))
        return v * k, w * k


def main():
    import rclpy
    import tf2_ros
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import OccupancyGrid, Path
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from scipy.ndimage import distance_transform_edt
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Bool

    class Noeud(Node):
        def __init__(self):
            super().__init__('garde_personne')
            self.garde, self.chemin, self.mur, self.oublies, self.t_cmd, self.v = Garde(), None, None, [], None, 0.0
            self.nuages = {}
            self.tf = tf2_ros.Buffer()
            self.ecoute = tf2_ros.TransformListener(self.tf, self)
            self.pub = self.create_publisher(Twist, 'cmd_vel_garde', 10)
            self.pub_etat = self.create_publisher(Bool, 'garde_personne/arret', 10)
            self.create_subscription(OccupancyGrid, '/map', self.cb_carte,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.create_subscription(Path, '/plan', self.cb_chemin, 1)
            self.create_subscription(Twist, 'cmd_vel_smoothed', self.cb_cmd, 10)
            for nom in ('scan_avant', 'scan_arriere'):
                self.create_subscription(LaserScan, '/' + nom, lambda m, n=nom: self.cb_scan(m, n), qos_profile_sensor_data)

        def t(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def cb_carte(self, m):
            g = np.array(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
            self.mur = distance_transform_edt(g < 50) * m.info.resolution < MASQUE_MUR
            self.res, self.ox, self.oy = m.info.resolution, m.info.origin.position.x, m.info.origin.position.y

        def cb_chemin(self, m):
            self.chemin = np.array([(p.pose.position.x, p.pose.position.y) for p in m.poses]).reshape(-1, 2)

        def pose(self, repere):
            q = self.tf.lookup_transform('map', repere, rclpy.time.Time()).transform
            r = q.rotation
            return q.translation.x, q.translation.y, math.atan2(2 * (r.w * r.z + r.x * r.y), 1 - 2 * (r.y ** 2 + r.z ** 2))

        def cb_scan(self, m, nom):
            if self.mur is None:
                return
            try:
                x, y, a = self.pose(m.header.frame_id)
                robot = self.pose('base_footprint')
            except tf2_ros.TransformException:
                return
            r = np.asarray(m.ranges)
            b = a + m.angle_min + np.arange(len(r)) * m.angle_increment
            ok = (r > m.range_min) & (r < min(m.range_max, 5.0))
            P = np.column_stack([x + r[ok] * np.cos(b[ok]), y + r[ok] * np.sin(b[ok])])
            i, j = ((P[:, 0] - self.ox) / self.res).astype(int), ((P[:, 1] - self.oy) / self.res).astype(int)
            dans = (i >= 0) & (j >= 0) & (i < self.mur.shape[1]) & (j < self.mur.shape[0])
            P, i, j = P[dans], i[dans], j[dans]
            P = P[~self.mur[j, i]]
            P = P[~((P[:, 0] > PORTE[0]) & (P[:, 0] < PORTE[1]) & (P[:, 1] > PORTE[2]) & (P[:, 1] < PORTE[3]))]
            for O in self.oublies:                 # objets poses, deja contournes
                P = P[np.hypot(P[:, None, 0] - O[None, :, 0], P[:, None, 1] - O[None, :, 1]).min(axis=1) > 0.15] if len(P) else P
            self.nuages[nom] = P
            avant = self.garde.arret is not None
            objets = self.garde.voir(self.t(), np.vstack(list(self.nuages.values())), self.chemin, robot, self.v)
            if objets is not None:
                self.oublies = (self.oublies + [objets])[-20:]
                self.get_logger().info('obstacle immobile : Nav2 le contourne')
            if (self.garde.arret is not None) != avant:
                self.get_logger().info('repart' if avant else f'arret : obstacle inconnu devant, frein {self.garde.frein:.2f} m/s2')
            self.pub_etat.publish(Bool(data=self.garde.arret is not None))

        def cb_cmd(self, m):
            t = self.t()
            dt = 0.0 if self.t_cmd is None else max(0.0, min(0.2, t - self.t_cmd))
            self.t_cmd = t
            m.linear.x, m.angular.z = self.garde.filtrer(dt, m.linear.x, m.angular.z)
            self.v = abs(m.linear.x)
            self.pub.publish(m)

    rclpy.init()
    try:
        rclpy.spin(Noeud())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
