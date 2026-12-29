#!/usr/bin/env python3
"""Film rejoue d'une mission : replace le robot a chaque pose du journal
(verite terrain enregistree par mission.py) dans le monde kenitra_film.sdf
(ombres, chemin planifie au sol) et enregistre une camera libre, placee devant le
robot et a sa gauche (visage, tablette et bras visibles), avec le temps, la
vitesse et la limite de zone incrustes. Le trajet est accelere, la porte presque
en temps reel (VITESSE_TRAJET, VITESSE_PORTE) ; le facteur est affiche.

Le film montre exactement le trajet de la mission ; il est rendu a part parce
qu'en navigation la camera perd des images (rendu des capteurs sur le processeur).

Dans Ubuntu, la simulation lancee avec
  ros2 launch robot_logistique_sim simulation.launch.py partie:=sim monde:=kenitra_film.sdf
puis : python3 rejouer.py <dossier resultats/essai> [images_par_seconde]
"""
import csv
import math
import os
import subprocess
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Float64

dossier = Path(sys.argv[1])
FPS = int(sys.argv[2]) if len(sys.argv) > 2 else 25

lignes = list(csv.DictReader(open(dossier / 'journal.csv')))
T = np.array([float(l['t']) for l in lignes])
X = np.array([float(l['x']) for l in lignes])
Y = np.array([float(l['y']) for l in lignes])
YAW = np.array([float(l['yaw']) for l in lignes])
V = np.array([float(l['v']) for l in lignes])
LIM = np.array([float(l['limite']) for l in lignes])
ok = np.isfinite(X) & np.isfinite(Y) & np.isfinite(YAW)
T, X, Y, YAW, V, LIM = (a[ok] for a in (T, X, Y, YAW, V, LIM))
# comme analyse.py : avant la premiere consigne, vitesses parasites de l'apparition
VC = np.array([float(l['v_cmd']) for l in lignes])[ok]
V[:np.argmax(np.abs(VC) > 0.005)] = 0.0
YAW = np.unwrap(YAW)
# bras et porte (journaux a partir de l'essai 21 ; avant : bras replie, porte absente)
COLS = ('q_lacet', 'q_epaule', 'q_coude', 'q_poignet', 'porte')
if 'porte' in lignes[0]:
    Q = np.array([[float(l[c]) for c in COLS] for l in lignes])[ok]
    PHASE = [l['phase'] for l, k in zip(lignes, ok) if k]
else:
    Q = np.tile([math.pi, 0.0, -2.9, -(math.pi - 2.9), 0.0], (len(T), 1))
    PHASE = ['navigation'] * len(T)
T = T - T[0]

VITESSE_TRAJET, VITESSE_PORTE = 4.5, 1.4      # secondes de mission par seconde de film
# camera dans le repere du robot (avant, gauche, hauteur) et hauteur visee [m]
CAMERA = tuple(float(v) for v in os.environ.get('CAMERA', '3.1,1.7,2.5,0.92').split(','))


def adoucir(u, sigma):
    """Moyenne gaussienne dans le temps : la camera ne suit pas les a-coups de cap."""
    g = np.arange(0, T[-1] + 0.05, 0.05)
    ug = np.interp(g, T, u)
    n = int(4 * sigma / 0.05)
    k = np.exp(-0.5 * (np.arange(-n, n + 1) * 0.05 / sigma) ** 2)
    return g, np.convolve(np.pad(ug, n, mode='edge'), k / k.sum(), mode='valid')


G, YAW_CAM = adoucir(YAW, 2.0)
_, X_CAM = adoucir(X, 0.4)
_, Y_CAM = adoucir(Y, 0.4)


def pose_camera(t):
    """Position, tangage et lacet de la camera a l'instant t."""
    x, y, a = (float(np.interp(t, G, u)) for u in (X_CAM, Y_CAM, YAW_CAM))
    av, ga, h, vise = CAMERA
    cx, cy = x + av * math.cos(a) - ga * math.sin(a), y + av * math.sin(a) + ga * math.cos(a)
    return cx, cy, h, math.atan2(h - vise, math.hypot(av, ga)), math.atan2(y - cy, x - cx)


class Camera(Node):
    def __init__(self):
        super().__init__('camera_film')
        self.n, self.img = 0, None
        self.verrou = threading.Lock()
        self.create_subscription(Image, '/camera_suivi/image', self.cb, qos_profile_sensor_data)
        self.pubs = [self.create_publisher(Float64, f'/bras/{n}', 10) for n in ('lacet', 'epaule', 'coude', 'poignet')]
        self.pubs.append(self.create_publisher(Float64, '/porte/angle', 10))

    def articulations(self, t):
        for k, pub in enumerate(self.pubs):
            pub.publish(Float64(data=float(np.interp(t, T, Q[:, k]))))

    def cb(self, m):
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
        with self.verrou:
            self.img, self.n = cv2.cvtColor(img, cv2.COLOR_RGB2BGR), self.n + 1

    def suivante(self, apres, attente=20.0):
        t0 = time.time()
        while time.time() - t0 < attente:
            with self.verrou:
                if self.n >= apres:
                    return self.img.copy()
            time.sleep(0.01)
        return None


def service(nom, type_req, req):
    return subprocess.run(['gz', 'service', '-s', f'/world/kenitra/{nom}', '--reqtype', type_req,
                           '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req', req],
                          capture_output=True, text=True, timeout=15).stdout


def creer_camera():
    sdf = ("<sdf version='1.9'><model name='camera_film'><static>true</static><link name='l'>"
           "<sensor name='camera_film' type='camera'><topic>camera_suivi/image</topic><update_rate>25</update_rate>"
           "<always_on>true</always_on><camera><horizontal_fov>1.0</horizontal_fov>"
           "<image><width>1280</width><height>720</height><format>R8G8B8</format></image>"
           "<clip><near>0.1</near><far>60</far></clip></camera></sensor></link></model></sdf>")
    for _ in range(30):                  # le monde peut mettre du temps a repondre
        if 'true' in service('create', 'gz.msgs.EntityFactory', f'sdf: "{sdf}"'):
            return
        time.sleep(3)
    sys.exit('camera non creee')


def placer(t):
    """Robot et camera a l'instant t, en un seul appel."""
    x, y, yaw = (float(np.interp(t, T, u)) for u in (X, Y, YAW))
    cx, cy, cz, p, a = pose_camera(t)
    cp, sp, ca, sa = math.cos(p / 2), math.sin(p / 2), math.cos(a / 2), math.sin(a / 2)
    service('set_pose_vector', 'gz.msgs.Pose_V',
            f'pose: {{name: "robot_logistique", position: {{x: {x:.4f}, y: {y:.4f}, z: 0.0}}, '
            f'orientation: {{x: 0, y: 0, z: {math.sin(yaw / 2):.6f}, w: {math.cos(yaw / 2):.6f}}}}}, '
            f'pose: {{name: "camera_film", position: {{x: {cx:.4f}, y: {cy:.4f}, z: {cz:.4f}}}, orientation: '
            f'{{x: {-sp * sa:.6f}, y: {sp * ca:.6f}, z: {cp * sa:.6f}, w: {cp * ca:.6f}}}}}')


MASQUE = cv2.imread(str(Path(__file__).resolve().parents[1] / 'maps' / 'zones_vitesse.pgm'), cv2.IMREAD_GRAYSCALE)


def zone(x, y):
    """Nom et limite de la zone de vitesse sous le robot (masque du filtre de Nav2)."""
    i = min(max(MASQUE.shape[0] - 1 - int(y / 0.1), 0), MASQUE.shape[0] - 1)
    j = min(max(int(x / 0.1), 0), MASQUE.shape[1] - 1)
    pct = round(100 * (255 - int(MASQUE[i, j])) / 255)
    if pct == 0:
        return 'open corridor, limit 1 m/s'
    if pct == 40:
        return 'corridor and turns, limit 0.4 m/s'
    return 'laboratory area, limit 0.3 m/s' if y < 6.5 else 'care area, limit 0.3 m/s'


# texte du film en anglais (les phases du journal restent en francais)
ANGLAIS = {'recalage devant la porte': 'lining up with the door', 'bras : deploiement': 'arm: unfolding',
           'bras : appui sur la porte': 'arm: touching the door', 'bras : ouverture de la porte': 'arm: opening the door',
           'passage de la porte': 'driving through the door', 'sortie de la porte': 'clearing the door',
           'bras : repli': 'arm: folding',
           'fermeture de la porte': 'arrived, staff close the door', 'arrivee': 'arrived'}


def phase(t):
    return PHASE[min(int(np.searchsorted(T, t)), len(PHASE) - 1)]


def incruster(img, t, v, x, y, facteur=None):
    ph = phase(t)
    texte = f't = {t:5.1f} s    v = {abs(v):4.2f} m/s' + '    ' + (zone(x, y) if ph == 'navigation' else ANGLAIS.get(ph, ph))
    cv2.rectangle(img, (0, img.shape[0] - 44), (img.shape[1], img.shape[0]), (40, 40, 40), -1)
    cv2.putText(img, texte, (18, img.shape[0] - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2,
                cv2.LINE_AA)
    if facteur:
        cv2.putText(img, f'speed x{facteur:g}', (img.shape[1] - 180, img.shape[0] - 14), cv2.FONT_HERSHEY_SIMPLEX,
                    0.8, (255, 255, 255), 2, cv2.LINE_AA)
    return img


def au_bras(t):
    return phase(t) not in ('navigation', 'arrivee', 'fermeture de la porte')


def main():
    rclpy.init()
    cam = Camera()
    threading.Thread(target=rclpy.spin, args=(cam,), daemon=True).start()
    creer_camera()
    if cam.suivante(1, attente=180) is None:
        sys.exit("pas d'image de la camera")

    def image(t, facteur, attendre=2):
        cam.articulations(t)
        placer(t)
        img = cam.suivante(cam.n + attendre)   # la derniere image est rendue apres le deplacement
        if img is None:
            return None
        return incruster(img, t, *(float(np.interp(t, T, u)) for u in (V, X, Y)), facteur)

    if os.environ.get('APERCU'):         # quelques images seulement, pour regler la vue
        for t in (float(v) for v in os.environ['APERCU'].split(',')):
            for _ in range(12):          # laisse au bras et a la porte le temps d'arriver
                image(t, 1)
            img = image(t, VITESSE_PORTE if au_bras(t) else VITESSE_TRAJET, 3)
            if img is not None:
                cv2.imwrite(str(dossier / f"apercu{os.environ.get('NOM', '')}_{int(t):03d}.png"), img)
        rclpy.shutdown()
        return
    instants, t = [], 0.0
    while t < T[-1]:
        instants.append(t)
        t += (VITESSE_PORTE if au_bras(t) else VITESSE_TRAJET) / FPS
    print(f'{len(instants)} images, {len(instants) / FPS:.1f} s de film', flush=True)
    sortie = dossier / 'film_rejoue.mp4'
    ff = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'bgr24', '-s', '1280x720',
                           '-r', str(FPS), '-i', '-', '-an', '-c:v', 'libx264', '-preset', 'slow', '-crf', '21',
                           '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(sortie)], stdin=subprocess.PIPE)
    manquees = 0
    for k, t in enumerate(instants):
        img = image(t, VITESSE_PORTE if au_bras(t) else VITESSE_TRAJET)
        if img is None:
            manquees += 1
            continue
        ff.stdin.write(img.tobytes())
        if k % (2 * FPS) == 0:
            print(f'{k} / {len(instants)} images, t = {t:.1f} s', flush=True)
    ff.stdin.close()
    ff.wait()
    print(f'ecrit {sortie} ; images manquees : {manquees}')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
