"""Carte Nav2, masque de vitesse et monde Gazebo a partir de la grille de Kenitra.

Entree : 03_matlab/carte/kenitra_grille.png (0,1 m par pixel, noir = occupe),
la meme grille que trajectoire.m (plan JICA 2006 de l'HGR Al Idrissi).
Sorties (dans le paquet) :
  maps/kenitra.pgm + .yaml          carte statique de Nav2 (murs seuls)
  maps/zones_vitesse.pgm + .yaml    masque du filtre de vitesse de Nav2 :
                                    couloirs sans limite, zones de soins 30 %
  worlds/kenitra.sdf                monde Gazebo : murs extrudes, brancard,
                                    chariot de soins, lumiere, sol
Les obstacles temporaires (brancard, chariot) ne sont PAS dans la carte de
Nav2 : le robot les decouvre au lidar, comme dans un vrai couloir.

Lancer depuis ce dossier : python generer_monde.py
"""
from pathlib import Path
import numpy as np
from PIL import Image
from scipy import ndimage

ICI = Path(__file__).resolve().parent
PAQUET = ICI.parent
GRILLE = PAQUET.parents[1] / '03_matlab' / 'carte' / 'kenitra_grille.png'
RES = 0.10
H_MUR = 2.5


# Zones et obstacles : memes valeurs que 03_matlab/trajectoire.m
def couloir(x, y):
    return ((x >= 20.9) & (x <= 38.7) & (y >= 15.0) & (y <= 17.8)) | \
           ((x >= 38.5) & (x <= 41.4) & (y <= 17.8))


# Porte battante a l'entree du laboratoire, ouverte par le bras du robot
# (option du rapport). Cloison en travers du couloir du labo (x 38,5 a 41,4),
# baie de 1,2 m, battant pousse vers le laboratoire (-y), charniere cote x mini.
PORTE_Y = 6.5          # plan de la cloison
CLOISON_E = 0.12       # epaisseur de la cloison
CHARNIERE_X = 39.42
BAIE = (39.40, 40.60)
BATTANT_L, BATTANT_E = 1.16, 0.04


def porte_sdf(h_mur, h_porte):
    """Cloison, linteau et battant commande en angle (sujet /porte/angle, rad, + = ouverture)."""
    yc = PORTE_Y
    pans = [(38.5, BAIE[0]), (BAIE[1], 41.4)]
    vis = []
    for k, (x1, x2) in enumerate(pans):
        vis.append((f'pan{k}', (x1 + x2) / 2, yc, h_mur / 2, x2 - x1, CLOISON_E, h_mur))
    if h_mur > h_porte + 0.01:
        vis.append(('linteau', sum(BAIE) / 2, yc, (h_mur + h_porte) / 2, BAIE[1] - BAIE[0], CLOISON_E, h_mur - h_porte))
    cadre = '\n'.join(f"""        <collision name="c_{n}"><pose>{x:.3f} {y:.3f} {z:.3f} 0 0 0</pose><geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry></collision>
        <visual name="v_{n}"><pose>{x:.3f} {y:.3f} {z:.3f} 0 0 0</pose><geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>
          <material><ambient>0.92 0.92 0.90 1</ambient><diffuse>0.92 0.92 0.90 1</diffuse></material></visual>"""
                      for n, x, y, z, sx, sy, sz in vis)
    hb = h_porte - 0.02
    return f"""    <model name="porte_labo">
      <link name="cadre">
        <inertial><mass>100</mass><inertia><ixx>10</ixx><iyy>10</iyy><izz>10</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
{cadre}
      </link>
      <joint name="fixe" type="fixed"><parent>world</parent><child>cadre</child></joint>
      <link name="battant">
        <pose>{CHARNIERE_X} {PORTE_Y} 0 0 0 0</pose>
        <inertial><pose>{BATTANT_L/2:.2f} 0 {h_porte/2:.2f} 0 0 0</pose><mass>15</mass>
          <inertia><ixx>5</ixx><iyy>7</iyy><izz>2</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
        <collision name="c"><pose>{BATTANT_L/2:.2f} 0 {0.01 + hb/2:.3f} 0 0 0</pose><geometry><box><size>{BATTANT_L} {BATTANT_E} {hb:.3f}</size></box></geometry></collision>
        <visual name="v"><pose>{BATTANT_L/2:.2f} 0 {0.01 + hb/2:.3f} 0 0 0</pose><geometry><box><size>{BATTANT_L} {BATTANT_E} {hb:.3f}</size></box></geometry>
          <material><ambient>0.55 0.66 0.78 1</ambient><diffuse>0.62 0.74 0.86 1</diffuse></material></visual>
        <visual name="plaque"><pose>0.875 {BATTANT_E/2 + 0.004:.3f} 1.32 0 0 0</pose><geometry><box><size>0.40 0.008 0.30</size></box></geometry>
          <material><ambient>0.75 0.76 0.78 1</ambient><diffuse>0.85 0.86 0.88 1</diffuse></material></visual>
      </link>
      <joint name="charniere" type="revolute"><parent>cadre</parent><child>battant</child>
        <pose>0 0 0 0 0 0</pose>
        <axis><xyz>0 0 -1</xyz><limit><lower>-0.05</lower><upper>1.7</upper></limit><dynamics><damping>5</damping></dynamics></axis>
      </joint>
      <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
        <joint_name>charniere</joint_name><topic>/porte/angle</topic>
        <use_velocity_commands>true</use_velocity_commands><cmd_max>2.0</cmd_max><cmd_min>-2.0</cmd_min>
      </plugin>
    </model>"""


# Personne des essais (essais.py) : cylindre visible des lidars, sans collision, sur une
# glissiere commandee en position (sujet /personne/x), dans l'axe de l'ouverture du mur
# est du couloir du laboratoire. Au repos (x = 42,3) le mur la cache au robot.
PERSONNE_X, PERSONNE_Y = 42.3, 12.7


def personne_sdf():
    return f"""    <model name="personne">
      <link name="rail"><inertial><mass>1</mass><inertia><ixx>1</ixx><iyy>1</iyy><izz>1</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial></link>
      <joint name="fixe" type="fixed"><parent>world</parent><child>rail</child></joint>
      <link name="corps">
        <pose>{PERSONNE_X} {PERSONNE_Y} 0.85 0 0 0</pose>
        <inertial><mass>10</mass><inertia><ixx>2</ixx><iyy>2</iyy><izz>0.2</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
        <visual name="v"><geometry><cylinder><radius>0.20</radius><length>1.70</length></cylinder></geometry>
          <material><ambient>0.85 0.45 0.30 1</ambient><diffuse>0.90 0.50 0.35 1</diffuse></material></visual>
      </link>
      <joint name="glissiere" type="prismatic"><parent>rail</parent><child>corps</child>
        <axis><xyz>1 0 0</xyz><limit><lower>-3.5</lower><upper>0.5</upper></limit></axis>
      </joint>
      <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
        <joint_name>glissiere</joint_name><topic>/personne/x</topic>
        <use_velocity_commands>true</use_velocity_commands><cmd_max>2.0</cmd_max><cmd_min>-2.0</cmd_min>
      </plugin>
    </model>"""


OBSTACLES = [  # nom, x1, x2, y1, y2, hauteur, couleur RGB
    ('brancard', 30.0, 32.0, 15.2, 15.9, 0.85, (0.75, 0.80, 0.85)),
    ('chariot_soins', 38.9, 39.5, 10.5, 11.5, 1.00, (0.30, 0.55, 0.70)),
]


def rectangles(masque):
    """Couvre les cellules vraies par des rectangles (fusion des lignes puis des colonnes)."""
    m = masque.copy()
    ny, nx = m.shape
    rects = []
    for j in range(ny):
        i = 0
        while i < nx:
            if not m[j, i]:
                i += 1
                continue
            i0 = i
            while i < nx and m[j, i]:
                i += 1
            i1 = i
            j1 = j + 1
            while j1 < ny and m[j1, i0:i1].all():
                j1 += 1
            m[j:j1, i0:i1] = False
            rects.append((i0, i1, j, j1))
    return rects


def main():
    g = np.array(Image.open(GRILLE).convert('L'))
    occ_img = g < 128                    # ligne 0 de l'image = y maximal
    ny, nx = occ_img.shape
    occ = np.flipud(occ_img)             # ligne 0 = y = 0
    xc = (np.arange(nx) + 0.5) * RES
    yc = (np.arange(ny) + 0.5) * RES
    XC, YC = np.meshgrid(xc, yc)

    (PAQUET / 'maps').mkdir(exist_ok=True)
    (PAQUET / 'worlds').mkdir(exist_ok=True)

    # 1. Carte statique (convention ROS : image du haut vers le bas, origine en bas a gauche)
    # Murs minces (bande de 0,3 m, comme les murs extrudes du monde Gazebo) ; le
    # coeur des zones pleines (hors batiment) devient "inconnu" (205). Avec des masses
    # pleines, AMCL jugeait vraisemblable une pose DANS le mur (chaque faisceau y
    # tombe sur de l'occupe) : derive laterale de 1,3 a 2,5 m au bout du couloir du
    # laboratoire (essais 7 a 12).
    bord_img = occ_img & ndimage.binary_dilation(~occ_img, iterations=3)
    carte = np.where(bord_img, 0, np.where(occ_img, 205, 254)).astype(np.uint8)
    # Cloison de la porte du laboratoire : un mur permanent, donc dans la carte.
    # Le battant n'y est pas : ouvert ou ferme, le robot le voit au lidar.
    cloison = (np.abs(YC - PORTE_Y) <= 0.1) & (((XC >= 38.5) & (XC <= BAIE[0])) | ((XC >= BAIE[1]) & (XC <= 41.4)))
    carte[np.flipud(cloison)] = 0
    Image.fromarray(carte).save(PAQUET / 'maps' / 'kenitra.pgm')
    (PAQUET / 'maps' / 'kenitra.yaml').write_text(
        'image: kenitra.pgm\nmode: trinary\nresolution: 0.1\norigin: [0.0, 0.0, 0.0]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n', encoding='utf-8', newline='\n')

    # 2. Masque du filtre de vitesse (type 1 : pourcentage de la vitesse max, 0 = pas de limite).
    #    En mode "scale", Nav2 lit p = (255 - pixel)/255 et la valeur 100*p.
    pct = np.where(couloir(XC, YC), 0, 30).astype(float)
    # Virages : 40 % (0,40 m/s). E1 porte sur la norme longitudinale + laterale ;
    # a 1 m/s dans le virage du labo (rayon ~ 0,8 m) la laterale atteignait 0,75 m/s^2
    # (essai 15). v^2 / R = 0,4^2 / 0,8 = 0,20, et avec 0,20 m/s^2 de freinage la norme
    # reste sous 0,3 (essai 19 a 55 % : 0,39). La zone commence 2,9 m avant le virage.
    pct[(XC >= 36.5) & (XC <= 41.4) & (YC >= 13.5) & (YC <= 17.8)] = 40
    # Premier virage, en sortie de zone de soins (0,92 m/s^2 lateral a l'essai 18)
    # et entre les deux virages (1 m sans limite : 0,89 m/s et 0,49 m/s^2 a l'essai 23)
    pct[(XC >= 31.5) & (XC <= 36.5) & (YC >= 15.0) & (YC <= 17.8)] = 40
    # Ouest du couloir principal : meme limite (sans elle, 1 m/s ; emprunte par la tournee)
    pct[(XC >= 20.9) & (XC <= 31.5) & (YC >= 15.0) & (YC <= 17.8)] = 40
    # Abords du laboratoire : 30 %, comme une zone de soins ; arrivee lente au poste
    # de reception au lieu d'un arret depuis 1 m/s.
    # Elle commence 3 m avant la porte : le robot s'y arrete pour l'ouvrir.
    # Entre le virage et cette zone, 40 % : a 1 m/s le robot n'avait pas fini de
    # freiner en arrivant a la porte (essai 22 : 0,34 m/s au but, puis 1,7 m/s^2).
    pct[(XC >= 38.5) & (XC <= 41.4) & (YC > 9.5) & (YC < 13.5)] = 40
    pct[(XC >= 38.5) & (XC <= 41.4) & (YC <= 9.5)] = 30
    masque = (255 - np.flipud(pct) * 255 / 100).round().astype(np.uint8)
    # zones_vitesse.pgm : les zones exigees (analyse, film). Nav2 lit une copie ou
    # chaque zone lente commence 0,4 m plus tot : le robot y entre deja freine
    # (essai 23 : 0,35 m/s sur les premiers centimetres de la zone a 0,3 m/s).
    # Les murs ne comptent pas : une salle ne ralentit pas le couloir voisin.
    Image.fromarray(masque).save(PAQUET / 'maps' / 'zones_vitesse.pgm')
    lim = np.where(occ, 100.0, np.where(pct > 0, pct, 100.0))
    lim = ndimage.minimum_filter(lim, size=9, mode='nearest')
    pct_nav = np.where(lim < 100, lim, 0.0)
    Image.fromarray((255 - np.flipud(pct_nav) * 255 / 100).round().astype(np.uint8)).save(
        PAQUET / 'maps' / 'zones_vitesse_nav.pgm')
    (PAQUET / 'maps' / 'zones_vitesse.yaml').write_text(
        'image: zones_vitesse_nav.pgm\nmode: scale\nresolution: 0.1\norigin: [0.0, 0.0, 0.0]\n'
        'negate: 0\noccupied_thresh: 1.0\nfree_thresh: 0.0\n', encoding='utf-8', newline='\n')

    # 3. Monde Gazebo : seules les cellules de bord (proches d'une cellule libre) sont extrudees
    libre = ~occ
    bord = occ & ndimage.binary_dilation(libre, iterations=3)
    rects = rectangles(bord)
    def blocs(h):
      murs = []
      for k, (i0, i1, j0, j1) in enumerate(rects):
        sx, sy = (i1 - i0) * RES, (j1 - j0) * RES
        cx, cy = (i0 + i1) / 2 * RES, (j0 + j1) / 2 * RES
        murs.append(f"""      <link name="m{k}">
        <pose>{cx:.3f} {cy:.3f} {h/2:.2f} 0 0 0</pose>
        <collision name="c"><geometry><box><size>{sx:.3f} {sy:.3f} {h}</size></box></geometry></collision>
        <visual name="v"><geometry><box><size>{sx:.3f} {sy:.3f} {h}</size></box></geometry>
          <material><ambient>0.92 0.92 0.90 1</ambient><diffuse>0.92 0.92 0.90 1</diffuse></material></visual>
      </link>""")
      return murs
    murs = blocs(H_MUR)
    obst = []
    for nom, x1, x2, y1, y2, h, (r, gg, b) in OBSTACLES:
        obst.append(f"""    <model name="{nom}">
      <static>true</static>
      <link name="l">
        <pose>{(x1+x2)/2:.2f} {(y1+y2)/2:.2f} {h/2:.2f} 0 0 0</pose>
        <collision name="c"><geometry><box><size>{x2-x1:.2f} {y2-y1:.2f} {h}</size></box></geometry></collision>
        <visual name="v"><geometry><box><size>{x2-x1:.2f} {y2-y1:.2f} {h}</size></box></geometry>
          <material><ambient>{r} {gg} {b} 1</ambient><diffuse>{r} {gg} {b} 1</diffuse></material></visual>
      </link>
    </model>""")
    lx, ly = nx * RES, ny * RES
    # Vitesse fixe de la simulation (0,35 x temps reel, toujours tenue) : le lisseur
    # de vitesse de Nav2 compte en temps reel, ses limites sont donc divisees par 2
    # dans regler_nav2.py pour valoir 0,3 m/s^2 en temps simule.
    RTF = 0.35   # 0,5 n'etait pas toujours tenu avec Nav2 (essai 18 : 0,46 m/s^2 a la sortie de zone)
    monde = f"""<?xml version="1.0"?>
<!-- Genere par scripts/generer_monde.py : aile mere-enfant, HGR Al Idrissi (Kenitra), plan JICA 2006 -->
<sdf version="1.9">
  <world name="kenitra">
    <physics name="4ms" type="ignored"><max_step_size>0.004</max_step_size><real_time_factor>{RTF}</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <scene><ambient>0.6 0.6 0.6 1</ambient><background>0.85 0.88 0.92 1</background><shadows>false</shadows></scene>
    <light type="directional" name="soleil">
      <cast_shadows>false</cast_shadows><pose>0 0 20 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse><specular>0.1 0.1 0.1 1</specular><direction>-0.3 0.2 -1</direction>
    </light>
    <model name="sol">
      <static>true</static>
      <link name="l">
        <collision name="c"><geometry><plane><normal>0 0 1</normal><size>{lx+20:.1f} {ly+20:.1f}</size></plane></geometry></collision>
        <visual name="v"><pose>{lx/2:.2f} {ly/2:.2f} 0 0 0 0</pose><geometry><plane><normal>0 0 1</normal><size>{lx:.1f} {ly:.1f}</size></plane></geometry>
          <material><ambient>0.88 0.91 0.95 1</ambient><diffuse>0.88 0.91 0.95 1</diffuse></material></visual>
        <visual name="couloir_1"><pose>29.8 16.4 0.002 0 0 0</pose><geometry><box><size>17.8 2.8 0.002</size></box></geometry>
          <material><ambient>0.97 0.97 0.97 1</ambient><diffuse>0.97 0.97 0.97 1</diffuse></material></visual>
        <visual name="couloir_2"><pose>39.95 8.9 0.002 0 0 0</pose><geometry><box><size>2.9 17.8 0.002</size></box></geometry>
          <material><ambient>0.97 0.97 0.97 1</ambient><diffuse>0.97 0.97 0.97 1</diffuse></material></visual>
      </link>
    </model>
    <model name="murs">
      <static>true</static>
{chr(10).join(murs)}
    </model>
{chr(10).join(obst)}
{porte_sdf(H_MUR, 2.05)}
{personne_sdf()}
  </world>
</sdf>
"""
    (PAQUET / 'worlds' / 'kenitra.sdf').write_text(monde, encoding='utf-8', newline='\n')

    # Variante pour le film rejoue (rejouer.py) : soleil incline avec ombres, murs
    # ombres (ambiante plus faible), chemin planifie trace au sol. Plus lente a
    # rendre : on ne l'utilise pas pour la navigation.
    # murs coupes a 1,2 m (vue en coupe) : a 2,5 m ils cachaient le robot a la camera de suivi
    film = monde.replace(chr(10).join(murs), chr(10).join(blocs(1.2))).replace(personne_sdf() + chr(10), '')
    # vue en coupe : pas de linteau, battant a 1,5 m pour garder la plaque que pousse la pince (1,32 m)
    film = film.replace(porte_sdf(H_MUR, 2.05), porte_sdf(1.2, 1.5))
    film = film.replace('<ambient>0.6 0.6 0.6 1</ambient>', '<ambient>0.62 0.62 0.65 1</ambient>')
    film = film.replace('<shadows>false</shadows>', '<shadows>true</shadows>')
    film = film.replace('<cast_shadows>false</cast_shadows>', '<cast_shadows>true</cast_shadows>')
    film = film.replace('<direction>-0.3 0.2 -1</direction>', '<direction>-0.5 0.35 -0.8</direction>')
    film = film.replace('<ambient>0.92 0.92 0.90 1</ambient><diffuse>0.92 0.92 0.90 1</diffuse>',
                        '<ambient>0.62 0.62 0.60 1</ambient><diffuse>0.95 0.95 0.93 1</diffuse>')
    plan = PAQUET.parent / 'resultats' / 'essai31_portee_corrigee' / 'plan.csv'
    if plan.exists():
        pts = np.loadtxt(plan, delimiter=',', skiprows=1)[::3]
        segs = []
        for k, ((x1, y1), (x2, y2)) in enumerate(zip(pts[:-1], pts[1:])):
            L = float(np.hypot(x2 - x1, y2 - y1))
            if L < 1e-3:
                continue
            segs.append(f"""        <visual name="p{k}"><pose>{(x1+x2)/2:.3f} {(y1+y2)/2:.3f} 0.004 0 0 {np.arctan2(y2-y1, x2-x1):.4f}</pose>
          <geometry><box><size>{L + 0.02:.3f} 0.05 0.002</size></box></geometry>
          <material><ambient>0.0 0.55 0.55 1</ambient><diffuse>0.0 0.62 0.62 1</diffuse></material></visual>""")
        film = film.replace('    <model name="murs">', f"""    <model name="chemin_planifie">
      <static>true</static>
      <link name="l">
{chr(10).join(segs)}
      </link>
    </model>
    <model name="murs">""")
    (PAQUET / 'worlds' / 'kenitra_film.sdf').write_text(film, encoding='utf-8', newline='\n')
    # Variante pour l'exploration en direct (lancer_interactif.sh, fenetres Gazebo et
    # RViz) : temps reel, murs coupes pour voir le robot depuis la camera libre.
    vivant = monde.replace(f'<real_time_factor>{RTF}</real_time_factor>', '<real_time_factor>1.0</real_time_factor>')
    vivant = vivant.replace(chr(10).join(murs), chr(10).join(blocs(1.2))).replace(personne_sdf() + chr(10), '')
    vivant = vivant.replace(porte_sdf(H_MUR, 2.05), porte_sdf(1.2, 1.5))
    (PAQUET / 'worlds' / 'kenitra_direct.sdf').write_text(vivant, encoding='utf-8', newline='\n')
    print(f'grille {nx} x {ny} ; {int(bord.sum())} cellules de bord -> {len(rects)} blocs de mur')


if __name__ == '__main__':
    main()
