#!/usr/bin/env python3
"""Coque du robot : ecrit les maillages de meshes/ (un fichier OBJ par organe et par couleur).

Reperes ROS (x vers l'avant, y vers la gauche, z vers le haut), en metres. Chaque organe est
decrit dans le repere de son segment (link) de robot.urdf.xacro ; les couleurs sont celles des
materiaux du meme fichier. Seule l'apparence est ici : collisions, masses, roues et lidars
restent dans l'URDF.

  python3 generer_robot.py
"""
import math
from pathlib import Path

import numpy as np

DOSSIER = Path(__file__).resolve().parent.parent / 'meshes'
R_ROUE = 0.075                      # base_link est a l'axe des roues
L_BRAS, L_PINCE = 0.48, 0.14        # segments du bras (memes valeurs que mission.py)
EPAULE = (0.14, 0.272, 1.455)       # epaule gauche dans le repere du robot (base_footprint)


class Maillage:
    def __init__(self):
        self.points, self.normales, self.faces, self.n = [], [], [], 0

    def ajouter(self, p, n, f):
        self.points.append(p)
        self.normales.append(n)
        self.faces.append(np.asarray(f) + self.n)
        self.n += len(p)

    def ecrire(self, chemin):
        p, n, f = np.vstack(self.points), np.vstack(self.normales), np.vstack(self.faces) + 1
        with open(chemin, 'w', newline='\n') as s:
            s.writelines(f'v {a:.4f} {b:.4f} {c:.4f}\n' for a, b, c in p)
            s.writelines(f'vn {a:.3f} {b:.3f} {c:.3f}\n' for a, b, c in n)
            s.writelines(f'f {a}//{a} {b}//{b} {c}//{c}\n' for a, b, c in f)


def rotation(axe, angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array({'x': [[1, 0, 0], [0, c, -s], [0, s, c]],
                     'y': [[c, 0, s], [0, 1, 0], [-s, 0, c]],
                     'z': [[c, -s, 0], [s, c, 0], [0, 0, 1]]}[axe])


def grille(p, ferme=True):
    """Surface passant par une grille de points (rangees de bas en haut, tour dans le sens direct)."""
    r, m, _ = p.shape
    a = np.arange(r * m).reshape(r, m)
    b = np.roll(a, -1, axis=1) if ferme else a[:, 1:]
    a = a if ferme else a[:, :-1]
    f = np.concatenate([np.stack([a[:-1], b[:-1], b[1:]], -1).reshape(-1, 3),
                        np.stack([a[:-1], b[1:], a[1:]], -1).reshape(-1, 3)])
    q = p.reshape(-1, 3)
    faces = np.cross(q[f[:, 1]] - q[f[:, 0]], q[f[:, 2]] - q[f[:, 0]])
    n = np.zeros_like(q)
    for k in range(3):
        np.add.at(n, f[:, k], faces)
    longueur = np.linalg.norm(n, axis=1, keepdims=True)
    return q, n / np.where(longueur > 0, longueur, 1), f


def corps(z0, z1, bas, haut, carre, arrondi, tours=8, points=72):
    """Volume a section arrondie : bas et haut = (profondeur x, largeur y), carre = exposant
    de la superellipse (2 : ellipse, grand : rectangle), arrondi = rayon des aretes."""
    t = np.arange(points) / points * 2 * math.pi
    forme = lambda v: np.sign(v) * np.abs(v) ** (2 / carre)
    cx, cy = forme(np.cos(t)), forme(np.sin(t))
    anneaux = [(z0, 0, 0)]
    for i in range(tours + 1):
        a = i / tours * math.pi / 2
        c = 2 * arrondi * (1 - math.sin(a))
        anneaux.append((z0 + arrondi * (1 - math.cos(a)), bas[0] - c, bas[1] - c))
    for i in range(1, 5):
        f = i / 5
        anneaux.append((z0 + arrondi + (z1 - z0 - 2 * arrondi) * f,
                        bas[0] + (haut[0] - bas[0]) * f, bas[1] + (haut[1] - bas[1]) * f))
    for i in range(tours + 1):
        a = i / tours * math.pi / 2
        c = 2 * arrondi * (1 - math.cos(a))
        anneaux.append((z1 - arrondi * (1 - math.sin(a)), haut[0] - c, haut[1] - c))
    anneaux.append((z1, 0, 0))
    return grille(np.array([np.stack([cx * x / 2, cy * y / 2, np.full(points, z)], -1)
                            for z, x, y in anneaux]))


def boite(dx, dy, dz, r=0.008):
    r = min(r, dx / 2.1, dy / 2.1, dz / 2.1)
    return corps(-dz / 2, dz / 2, (dx, dy), (dx, dy), 14, r, tours=4, points=64)


def cylindre(r, h, arrondi=0.003):
    return corps(-h / 2, h / 2, (2 * r, 2 * r), (2 * r, 2 * r), 2, arrondi, tours=3, points=40)


def capsule(r, longueur):
    """Capsule d'axe z, de bout en bout."""
    return corps(-longueur / 2, longueur / 2, (2 * r, 2 * r), (2 * r, 2 * r), 2, r * 0.999, points=36)


def sphere(r):
    return capsule(r, 2 * r)


def bombee(largeur, hauteur, ep, colonnes=24):
    """Plaque verticale qui epouse la face avant du meuble."""
    y = np.linspace(-largeur / 2, largeur / 2, colonnes)
    x = facade(y)
    z = np.array([-hauteur / 2, hauteur / 2])
    avant = np.array([np.stack([x + ep / 2, y, np.full(colonnes, k)], -1) for k in z])
    arriere = avant - [ep, 0, 0]
    tour = np.concatenate([avant, arriere[:, ::-1]], axis=1)
    p, n, f = grille(tour)
    bords = []
    for k, sens in ((0, 1), (1, -1)):
        base = k * 2 * colonnes
        for i in range(colonnes - 1):
            a, b = base + i, base + i + 1
            c, d = base + 2 * colonnes - 1 - i, base + 2 * colonnes - 2 - i
            bords += [(a, c, b), (b, c, d)] if sens == 1 else [(a, b, c), (b, d, c)]
    return p, n, np.vstack([f, bords])


# Meuble : 0,56 m de profondeur, 0,60 m de largeur
MEUBLE, CARRE = (0.56, 0.60), 4.2


def facade(y):
    return MEUBLE[0] / 2 * (1 - np.abs(2 * np.asarray(y) / MEUBLE[1]) ** CARRE) ** (1 / CARRE)


ORGANES = {}


def poser(organe, couleur, forme, position=(0, 0, 0), *tournes):
    p, n, f = forme
    for axe, angle in tournes:
        m = rotation(axe, angle)
        p, n = p @ m.T, n @ m.T
    ORGANES.setdefault((organe, couleur), Maillage()).ajouter(p + np.asarray(position), n, f)


def base():
    """Gabarit de 0,70 m : les lidars restent aux deux memes coins, juste sous la coque."""
    def z(v):
        return v - R_ROUE
    poser('base', 'noir', corps(z(0.03), z(0.325), (0.68, 0.68), (0.70, 0.70), 9, 0.03))
    poser('base', 'gris_clair', corps(z(0.315), z(0.41), (0.69, 0.69), (0.57, 0.61), 6, 0.03))
    poser('base', 'lumiere', boite(0.012, 0.12, 0.014), (0.349, 0, z(0.25)))


def meuble():
    """Trois facades de tiroir. Les deux du bas forment un seul tiroir profond : il recoit le
    conteneur isotherme du rapport (0,48 x 0,38 x 0,33 m a l'exterieur)."""
    poser('meuble', 'blanc', corps(0.40, 1.0, MEUBLE, MEUBLE, CARRE, 0.03))
    poser('meuble', 'anthracite', bombee(0.51, 0.53, 0.008), (0.001, 0, 0.705))
    for z in (0.881, 0.705, 0.529):
        poser('meuble', 'gris_clair', bombee(0.496, 0.166, 0.018), (0.005, 0, z))
        poser('meuble', 'anthracite', bombee(0.17, 0.026, 0.012), (0.0125, 0, z + 0.046))
        poser('meuble', 'vert', sphere(0.009), (float(facade(0.2)) + 0.015, -0.2, z + 0.046))
    poser('meuble', 'sarcelle', corps(0.985, 1.03, (0.59, 0.63), (0.59, 0.63), CARRE, 0.02))


def buste():
    poser('buste', 'blanc', corps(1.01, 1.13, (0.56, 0.60), (0.34, 0.40), 3.6, 0.03))
    poser('buste', 'blanc', corps(1.10, 1.52, (0.32, 0.42), (0.25, 0.34), 3.4, 0.07))
    poser('buste', 'sarcelle', corps(1.135, 1.16, (0.328, 0.428), (0.324, 0.424), 3.4, 0.01))
    # Tablette : le trajet vers le laboratoire
    t = ('y', -0.085)
    centre = np.array([0.153, -0.03, 1.33])
    m = rotation(*t)
    def ecran(couleur, dy, dz, y, z, ep=0.002, av=0.0105):
        poser('buste', couleur, boite(ep, dy, dz, 0.001), centre + m @ np.array([av, y, z]), t)
    poser('buste', 'noir', boite(0.02, 0.25, 0.17), centre, t)
    ecran('ecran', 0.226, 0.148, 0, 0)
    for dy, dz, y, z in ((0.06, 0.044, 0.068, 0.042), (0.05, 0.044, 0.0, 0.042), (0.055, 0.07, -0.07, 0.03),
                         (0.08, 0.04, 0.058, -0.044), (0.095, 0.03, -0.045, -0.05)):
        ecran('bleu_pale', dy, dz, y, z, av=0.0115)
    for dy, dz, y, z in ((0.12, 0.007, 0.022, 0.0), (0.007, 0.024, -0.038, -0.0105), (0.05, 0.007, -0.0595, -0.021)):
        ecran('sarcelle', dy, dz, y, z, av=0.0125)
    for couleur, y, z in (('anthracite', 0.082, 0.0), ('corail', -0.0845, -0.021)):
        poser('buste', couleur, cylindre(0.009, 0.004, 0.001), centre + m @ np.array([0.013, y, z]),
              ('y', math.pi / 2), t)
    # Tete
    poser('buste', 'gris_joint', cylindre(0.045, 0.10), (0, 0, 1.55))
    poser('buste', 'sarcelle', cylindre(0.052, 0.014), (0, 0, 1.535))
    poser('buste', 'blanc', corps(1.57, 1.83, (0.23, 0.29), (0.25, 0.32), 3.3, 0.085))
    poser('buste', 'noir', boite(0.06, 0.262, 0.176, 0.028), (0.098, 0, 1.696))
    for c in (-1, 1):
        poser('buste', 'sarcelle', cylindre(0.043, 0.024), (0, c * 0.158, 1.70), ('x', math.pi / 2))
        poser('buste', 'lumiere', capsule(0.017, 0.06), (0.119, c * 0.057, 1.71))
    for k in range(13):
        a = math.pi * (1.1 + 0.8 * k / 12)
        poser('buste', 'lumiere', sphere(0.0052), (0.1275, 0.026 * math.cos(a), 1.664 + 0.026 * math.sin(a)))
    # Epaule, du buste au premier axe du bras
    ex, ey, ez = EPAULE
    debut, fin = np.array([0.03, 0.12, ez - 0.02]), np.array([ex, ey, ez - 0.115])
    v = fin - debut
    poser('buste', 'blanc', capsule(0.05, np.linalg.norm(v) + 0.10), (debut + fin) / 2,
          ('y', math.acos(v[2] / np.linalg.norm(v))), ('z', math.atan2(v[1], v[0])))


def bras():
    couche = ('y', math.pi / 2)
    poser('bras_socle', 'gris_joint', cylindre(0.046, 0.05), (0, 0, 0.045))
    poser('bras_socle', 'sarcelle', cylindre(0.049, 0.014), (0, 0, 0.045))
    for nom, r in (('bras_1', 0.046), ('bras_2', 0.040)):
        poser(nom, 'blanc', sphere(r * 1.15))
        poser(nom, 'blanc', capsule(r, L_BRAS), (L_BRAS / 2, 0, 0), couche)
        poser(nom, 'sarcelle', cylindre(r * 1.06, 0.018), (0.085, 0, 0), couche)
    poser('bras_pince', 'gris_joint', sphere(0.043))
    poser('bras_pince', 'sarcelle', boite(0.04, 0.085, 0.055), (0.045, 0, 0))
    for c in (-1, 1):
        poser('bras_pince', 'noir', boite(0.075, 0.018, 0.034), (L_PINCE - 0.0375, c * 0.030, 0))


def main():
    base()
    meuble()
    buste()
    bras()
    DOSSIER.mkdir(exist_ok=True)
    for ancien in DOSSIER.glob('*.obj'):
        ancien.unlink()
    for (organe, couleur), maillage in ORGANES.items():
        maillage.ecrire(DOSSIER / f'{organe}__{couleur}.obj')
    print(f'{len(ORGANES)} maillages, {sum(m.n for m in ORGANES.values())} points')


if __name__ == '__main__':
    main()
