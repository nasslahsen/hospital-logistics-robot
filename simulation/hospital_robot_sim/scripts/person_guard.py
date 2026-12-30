#!/usr/bin/env python3
"""Guard for people: gentle stop and wait, between the velocity smoother and the collision monitor.

  velocity_smoother -> cmd_vel_smoothed -> person_guard -> cmd_vel_garde -> collision_monitor -> cmd_vel

Why (results/person_series/before, 1 success out of 15): without it, the robot drove up to the 5 cm stop
zone, braked at 2 m/s^2, then turned in front of the person to go around them.

1. A point seen by a lidar and missing from the map of the walls is an unknown obstacle.
2. If it is in the band that the robot is about to sweep (Nav2's path, over a length that grows with the
   speed), the robot stops with just enough deceleration and no longer turns.
3. The band is then frozen: the robot leaves once it has been clear for ATTENTE_LIBRE, even if Nav2 has
   already found a detour. The person goes first.
4. An obstacle that has not moved after ATTENTE_MAX is taken for an object left there: Nav2 goes around it.

The node only uses the sensors, the map and AMCL. The collision monitor stays behind it, unchanged.
Limit: a person against a wall (closer than MASQUE_MUR) is only seen by the collision monitor.
"""
import math

import numpy as np

DEMI = 0.35                       # half of the robot's width [m]
MARGE_LAT = 0.12                  # margin on each side of the band [m]
T_REACTION = 0.30                 # 10 Hz scans, transform, command [s]
A_DOUX, A_FREIN = 0.20, 0.95      # gentle deceleration; brake alone, on the flat, torque -10 % (stopping_distance.m) [m/s^2]
A_REPRISE = 0.12                  # like the velocity smoother [m/s^2]
GARDE = 0.30                      # distance wanted between the stopped robot and the person [m]
PORTEE_MIN = 1.80                 # the band is never shorter than this [m]
ATTENTE_LIBRE, ATTENTE_MAX = 1.0, 15.0
MASQUE_MUR = 0.25                 # a point closer than 0.25 m to a wall of the map is a wall (AMCL: 0.25 m at worst) [m]
PORTE = (38.3, 41.5, 5.2, 6.8)    # the laboratory door and its swing: handled by mission.py
POINTS_MIN = 3


def longueur_bande(v):
    """Length watched in front of the robot: reaction, gentle braking, then the distance kept."""
    return max(PORTEE_MIN, v * T_REACTION + v * v / (2 * A_DOUX) + GARDE)


def deceleration(v, libre, reaction=T_REACTION):
    """Deceleration to stop at GARDE from the obstacle, between A_DOUX and A_FREIN."""
    reste = libre - GARDE - v * reaction
    return A_FREIN if reste <= 0 else min(A_FREIN, max(A_DOUX, v * v / (2 * reste)))


def bande(chemin, x, y, yaw, longueur):
    """Part of the path in front of the robot, about every 5 cm; straight on if there is no path."""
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
    """Distance between the robot's front and the first obstacle in the band (inf if it is clear)."""
    if len(points) < POINTS_MIN:
        return math.inf
    d = np.hypot(points[:, None, 0] - axe[None, :, 0], points[:, None, 1] - axe[None, :, 1])
    k = d.argmin(axis=1)
    dedans = d[np.arange(len(points)), k] < DEMI + MARGE_LAT
    return math.inf if dedans.sum() < POINTS_MIN else float(max(0.0, np.sort(u[k[dedans]])[POINTS_MIN - 1] - DEMI))


class Garde:
    """The decision, without ROS: scans and path in, allowed speed out."""

    def __init__(self):
        self.arret, self.vitesse_max, self.frein = None, math.inf, A_DOUX
        self.libre_depuis = self.debut = None

    def voir(self, t, points, chemin, pose, v):
        """New scan: `points` unknown to the map, in the map frame. Returns the points to forget."""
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
        # the person is still coming closer: brake harder if needed (libre is counted from where the decision was made)
        parcouru = math.hypot(pose[0] - axe[0][0], pose[1] - axe[0][1])
        self.frein = max(self.frein, deceleration(self.vitesse_max, libre - parcouru, 0.05)) if self.vitesse_max > 0.05 else self.frein
        return None

    def filtrer(self, dt, v, w):
        """Allowed command: the same curvature, slower. At a standstill, no turning."""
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
            for O in self.oublies:                 # objects left there, already avoided
                P = P[np.hypot(P[:, None, 0] - O[None, :, 0], P[:, None, 1] - O[None, :, 1]).min(axis=1) > 0.15] if len(P) else P
            self.nuages[nom] = P
            avant = self.garde.arret is not None
            objets = self.garde.voir(self.t(), np.vstack(list(self.nuages.values())), self.chemin, robot, self.v)
            if objets is not None:
                self.oublies = (self.oublies + [objets])[-20:]
                self.get_logger().info('obstacle that does not move: Nav2 goes around it')
            if (self.garde.arret is not None) != avant:
                self.get_logger().info('moving again' if avant else f'stop: unknown obstacle ahead, braking at {self.garde.frein:.2f} m/s2')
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
