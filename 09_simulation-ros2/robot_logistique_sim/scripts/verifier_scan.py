#!/usr/bin/env python3
"""Controle lidar / carte : place le robot a une pose connue (gz set_pose), lit un
balayage de chaque lidar, le projette sur la carte avec la pose vraie et le
montage du lidar (TF), et mesure l'ecart de chaque point au mur le plus proche.

Simulation lancee avec partie:=sim. Usage : python3 verifier_scan.py x y yaw_deg sortie.png
"""
import math
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy import ndimage
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

X, Y, YAW = float(sys.argv[1]), float(sys.argv[2]), math.radians(float(sys.argv[3]))
SORTIE = Path(sys.argv[4])
CARTE = Path(__file__).resolve().parents[1] / 'maps' / 'kenitra.pgm'
RES = 0.1

brut = CARTE.read_bytes()
lignes = brut.split(b'\n')
dims = [l for l in lignes[1:4] if not l.startswith(b'#')][0]
w, h = map(int, dims.split())
occ = np.frombuffer(brut[-w * h:], np.uint8).reshape(h, w) < 50
dist_mur = ndimage.distance_transform_edt(~occ) * RES


def ecart(px, py):
    i = np.clip((h - 1 - py / RES).astype(int), 0, h - 1)
    j = np.clip((px / RES).astype(int), 0, w - 1)
    return dist_mur[i, j]


class Lecteur(Node):
    def __init__(self):
        super().__init__('verifier_scan', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.scans = {}
        self.tf = Buffer()
        TransformListener(self.tf, self)
        for t in ('scan_avant', 'scan_arriere'):
            self.create_subscription(LaserScan, '/' + t, lambda m, t=t: self.scans.__setitem__(t, m),
                                     qos_profile_sensor_data)


def main():
    req = (f'name: "robot_logistique", position: {{x: {X}, y: {Y}, z: 0.0}}, '
           f'orientation: {{x: 0, y: 0, z: {math.sin(YAW / 2)}, w: {math.cos(YAW / 2)}}}')
    subprocess.run(['gz', 'service', '-s', '/world/kenitra/set_pose', '--reqtype', 'gz.msgs.Pose',
                    '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', req], check=False)
    rclpy.init()
    n = Lecteur()
    t0 = time.time()
    while time.time() - t0 < 8:
        rclpy.spin_once(n, timeout_sec=0.1)
    n.scans.clear()
    while len(n.scans) < 2 and time.time() - t0 < 40:
        rclpy.spin_once(n, timeout_sec=0.1)
    fig, ax = plt.subplots(figsize=(8, 8))
    ax.imshow(occ, cmap='Greys', origin='upper', extent=(0, w * RES, 0, h * RES))
    for nom, couleur in (('scan_avant', 'tab:red'), ('scan_arriere', 'tab:blue')):
        m = n.scans.get(nom)
        if m is None:
            print(nom, ': pas de balayage')
            continue
        tr = n.tf.lookup_transform('base_footprint', m.header.frame_id, rclpy.time.Time())
        q = tr.transform.rotation
        lyaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
        lx, ly = tr.transform.translation.x, tr.transform.translation.y
        r = np.array(m.ranges)
        a = m.angle_min + np.arange(len(r)) * m.angle_increment
        ok = np.isfinite(r) & (r > m.range_min) & (r < m.range_max)
        bx = lx + r[ok] * np.cos(a[ok] + lyaw)
        by = ly + r[ok] * np.sin(a[ok] + lyaw)
        px = X + bx * math.cos(YAW) - by * math.sin(YAW)
        py = Y + bx * math.sin(YAW) + by * math.cos(YAW)
        e = ecart(px, py)
        print(f'{nom} : repere {m.header.frame_id}, montage ({lx:.2f}, {ly:.2f}, {math.degrees(lyaw):.0f} deg), '
              f'{ok.sum()} points, ecart au mur median {np.median(e):.2f} m, > 0,3 m : {(e > 0.3).mean():.0%}')
        ax.scatter(px, py, s=3, c=couleur, label=nom)
    ax.plot(X, Y, 'g^', ms=10)
    ax.set_xlim(X - 8, X + 8)
    ax.set_ylim(Y - 8, Y + 8)
    ax.legend()
    fig.savefig(SORTIE, dpi=110)
    print('ecrit', SORTIE)


if __name__ == '__main__':
    main()
