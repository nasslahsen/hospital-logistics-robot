"""Verifie la table DH du bras (rapport, section sur le bras) contre robot.urdf.xacro.

Tire 2 000 configurations au hasard et compare la position du bout de la pince
donnee par la table DH et par les articulations du modele simule. Sans ROS :
    python verifier_dh.py
"""
import math
import re
from pathlib import Path

import numpy as np

URDF = Path(__file__).resolve().parents[1] / 'urdf' / 'robot.urdf.xacro'
ORIGINE = (0.14, 0.272, 1.365)                      # O0 dans le repere du robot
TABLE = [(0.09, 0.0, -math.pi / 2), (0.0, 0.48, 0.0), (0.0, 0.48, 0.0), (0.0, 0.14, 0.0)]   # d, a, alpha
PINCE = 0.14                                        # poignet -> bout des doigts, le long de x
FIXES = ('base_joint', 'casiers_joint', 'buste_joint')
MOBILES = ('bras_lacet', 'bras_epaule', 'bras_coude', 'bras_poignet')


def dh(theta, d, a, alpha):
    """Rot_z(theta) Trans_z(d) Trans_x(a) Rot_x(alpha)."""
    c, s, ca, sa = math.cos(theta), math.sin(theta), math.cos(alpha), math.sin(alpha)
    return np.array([[c, -s * ca, s * sa, a * c], [s, c * ca, -c * sa, a * s], [0, sa, ca, d], [0, 0, 0, 1]])


def par_dh(q):
    T = np.eye(4)
    T[:3, 3] = ORIGINE
    for angle, ligne in zip(q, TABLE):
        T = T @ dh(angle, *ligne)
    return T[:3, 3]


def lire_urdf():
    texte = URDF.read_text(encoding='utf-8')
    valeurs = {k: float(v) for k, v in re.findall(r'<xacro:property name="(\w+)" value="([-\d.]+)"', texte)}
    J = {}
    for nom in FIXES + MOBILES:
        bloc = re.search(rf'<joint name="{nom}".*?</joint>', texte, re.S)[0]
        xyz = re.search(r'<origin xyz="([^"]+)"', bloc)[1].split()
        axe = re.search(r'<axis xyz="([^"]+)"', bloc)
        J[nom] = ([valeurs[v[2:-1]] if v.startswith('$') else float(v) for v in xyz],
                  axe and [float(v) for v in axe[1].split()])
    return J


def par_urdf(J, q):
    T = np.eye(4)
    for nom, angle in zip(FIXES + MOBILES, (0.0,) * len(FIXES) + tuple(q)):
        origine, axe = J[nom]
        H = np.eye(4)
        if axe:                                     # formule de Rodrigues
            x, y, z = axe
            K = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
            H[:3, :3] += math.sin(angle) * K + (1 - math.cos(angle)) * K @ K
        H[:3, 3] = origine
        T = T @ H
    return (T @ np.array([PINCE, 0, 0, 1]))[:3]


def ecart_max(n=2000):
    J, tirage = lire_urdf(), np.random.default_rng(1).uniform(-3, 3, (n, 4))
    return max(float(np.linalg.norm(par_dh(q) - par_urdf(J, q))) for q in tirage)


if __name__ == '__main__':
    print(f'ecart maximal DH / modele simule sur 2000 configurations : {ecart_max():.1e} m')
    q = np.radians([-20.6, -45.9, 133.3, -87.4])
    print('porte fermee : pince en', par_dh(q).round(2), 'm')
