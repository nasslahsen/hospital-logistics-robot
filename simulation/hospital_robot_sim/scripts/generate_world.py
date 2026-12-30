"""Nav2 map, speed mask and Gazebo world from the Kenitra grid.

Input: matlab/map/kenitra_grid.png (0.1 m per pixel, black = occupied),
the same grid as path_tracking.m (JICA 2006 plan of the Al Idrissi hospital).
Outputs (in the package):
  maps/kenitra.pgm + .yaml          Nav2's static map (walls only)
  maps/speed_zones.pgm + .yaml      mask of Nav2's speed filter:
                                    corridors without a limit, care areas 30 %
  worlds/kenitra.sdf                Gazebo world: extruded walls, stretcher,
                                    care trolley, light, floor
The temporary obstacles (stretcher, trolley) are NOT in Nav2's map:
the robot discovers them with its lidars, as in a real corridor.

Run from this folder: python generate_world.py
"""
from pathlib import Path
import numpy as np
from PIL import Image
from scipy import ndimage

ICI = Path(__file__).resolve().parent
PAQUET = ICI.parent
GRILLE = PAQUET.parents[1] / 'matlab' / 'map' / 'kenitra_grid.png'
RES = 0.10
H_MUR = 2.5


# Zones and obstacles: same values as matlab/path_tracking.m
def couloir(x, y):
    return ((x >= 20.9) & (x <= 38.7) & (y >= 15.0) & (y <= 17.8)) | \
           ((x >= 38.5) & (x <= 41.4) & (y <= 17.8))


# Swing door at the entrance of the laboratory, opened by the robot's arm
# (an option in the report). Partition across the laboratory corridor (x 38.5 to 41.4),
# 1.2 m opening, door pushed towards the laboratory (-y), hinge on the low x side.
PORTE_Y = 6.5          # plane of the partition
CLOISON_E = 0.12       # thickness of the partition
CHARNIERE_X = 39.42
BAIE = (39.40, 40.60)
BATTANT_L, BATTANT_E = 1.16, 0.04


def porte_sdf(h_mur, h_porte):
    """Partition, lintel and door driven by its angle (topic /porte/angle, rad, + = opening)."""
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


# The person of the trials (trials.py): a cylinder that the lidars see, without collision, on a
# slide driven in position (topic /personne/x), in line with the opening of the wall
# east of the laboratory corridor. At rest (x = 42.3) the wall hides them from the robot.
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


OBSTACLES = [  # name, x1, x2, y1, y2, height, RGB colour
    ('brancard', 30.0, 32.0, 15.2, 15.9, 0.85, (0.75, 0.80, 0.85)),
    ('chariot_soins', 38.9, 39.5, 10.5, 11.5, 1.00, (0.30, 0.55, 0.70)),
]


def rectangles(masque):
    """Covers the true cells with rectangles (merges along rows, then columns)."""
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
    occ_img = g < 128                    # row 0 of the image = highest y
    ny, nx = occ_img.shape
    occ = np.flipud(occ_img)             # row 0 = y = 0
    xc = (np.arange(nx) + 0.5) * RES
    yc = (np.arange(ny) + 0.5) * RES
    XC, YC = np.meshgrid(xc, yc)

    (PAQUET / 'maps').mkdir(exist_ok=True)
    (PAQUET / 'worlds').mkdir(exist_ok=True)

    # 1. Static map (ROS convention: image from top to bottom, origin at the bottom left)
    # Thin walls (0.3 m band, like the extruded walls of the Gazebo world); the
    # core of the solid areas (outside the building) becomes "unknown" (205). With solid
    # blocks, AMCL found a pose INSIDE the wall likely (every beam there
    # falls on occupied cells): sideways drift of 1.3 to 2.5 m at the end of the
    # laboratory corridor (runs 7 to 12).
    bord_img = occ_img & ndimage.binary_dilation(~occ_img, iterations=3)
    carte = np.where(bord_img, 0, np.where(occ_img, 205, 254)).astype(np.uint8)
    # Partition of the laboratory door: a permanent wall, so it is in the map.
    # The door is not: open or closed, the robot sees it with its lidar.
    cloison = (np.abs(YC - PORTE_Y) <= 0.1) & (((XC >= 38.5) & (XC <= BAIE[0])) | ((XC >= BAIE[1]) & (XC <= 41.4)))
    carte[np.flipud(cloison)] = 0
    Image.fromarray(carte).save(PAQUET / 'maps' / 'kenitra.pgm')
    (PAQUET / 'maps' / 'kenitra.yaml').write_text(
        'image: kenitra.pgm\nmode: trinary\nresolution: 0.1\norigin: [0.0, 0.0, 0.0]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n', encoding='utf-8', newline='\n')

    # 2. Mask of the speed filter (type 1: percentage of the top speed, 0 = no limit).
    #    In "scale" mode, Nav2 reads p = (255 - pixel)/255 and the value 100*p.
    pct = np.where(couloir(XC, YC), 0, 30).astype(float)
    # Bends: 40 % (0.40 m/s). E1 is about the longitudinal + lateral norm;
    # at 1 m/s in the laboratory bend (radius ~ 0.8 m) the lateral part reached 0.75 m/s^2
    # (run 15). v^2 / R = 0.4^2 / 0.8 = 0.20, and with 0.20 m/s^2 of braking the norm
    # stays under 0.3 (run 19 at 55 %: 0.39). The zone starts 2.9 m before the bend.
    pct[(XC >= 36.5) & (XC <= 41.4) & (YC >= 13.5) & (YC <= 17.8)] = 40
    # First bend, on leaving the care area (0.92 m/s^2 lateral in run 18)
    # and between the two bends (1 m without a limit: 0.89 m/s and 0.49 m/s^2 in run 23)
    pct[(XC >= 31.5) & (XC <= 36.5) & (YC >= 15.0) & (YC <= 17.8)] = 40
    # West of the main corridor: same limit (without it, 1 m/s; used by the tour)
    pct[(XC >= 20.9) & (XC <= 31.5) & (YC >= 15.0) & (YC <= 17.8)] = 40
    # Around the laboratory: 30 %, like a care area; slow arrival at the reception
    # desk instead of a stop from 1 m/s.
    # It starts 3 m before the door: the robot stops there to open it.
    # Between the bend and this zone, 40 %: at 1 m/s the robot had not finished
    # braking when it reached the door (run 22: 0.34 m/s at the goal, then 1.7 m/s^2).
    pct[(XC >= 38.5) & (XC <= 41.4) & (YC > 9.5) & (YC < 13.5)] = 40
    pct[(XC >= 38.5) & (XC <= 41.4) & (YC <= 9.5)] = 30
    masque = (255 - np.flipud(pct) * 255 / 100).round().astype(np.uint8)
    # speed_zones.pgm: the required zones (analysis, film). Nav2 reads a copy where
    # each slow zone starts 0.4 m earlier: the robot has already slowed down when it enters
    # (run 23: 0.35 m/s over the first centimetres of the 0.3 m/s zone).
    # Walls do not count: a room does not slow down the corridor next to it.
    Image.fromarray(masque).save(PAQUET / 'maps' / 'speed_zones.pgm')
    lim = np.where(occ, 100.0, np.where(pct > 0, pct, 100.0))
    lim = ndimage.minimum_filter(lim, size=9, mode='nearest')
    pct_nav = np.where(lim < 100, lim, 0.0)
    Image.fromarray((255 - np.flipud(pct_nav) * 255 / 100).round().astype(np.uint8)).save(
        PAQUET / 'maps' / 'speed_zones_nav.pgm')
    (PAQUET / 'maps' / 'speed_zones.yaml').write_text(
        'image: speed_zones_nav.pgm\nmode: scale\nresolution: 0.1\norigin: [0.0, 0.0, 0.0]\n'
        'negate: 0\noccupied_thresh: 1.0\nfree_thresh: 0.0\n', encoding='utf-8', newline='\n')

    # 3. Gazebo world: only the edge cells (close to a free cell) are extruded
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
    # Fixed speed of the simulation (0.35 x real time, always kept): Nav2's velocity
    # smoother counts in real time, so its limits are scaled down
    # in configure_nav2.py to be worth 0.3 m/s^2 in simulated time.
    RTF = 0.35   # 0.5 was not always kept with Nav2 (run 18: 0.46 m/s^2 on leaving a zone)
    monde = f"""<?xml version="1.0"?>
<!-- Written by scripts/generate_world.py: mother and child wing, HGR Al Idrissi (Kenitra), JICA plan 2006 -->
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

    # Version for the replayed film (replay.py): low sun with shadows, shaded
    # walls (less ambient light), planned path drawn on the floor. Slower to
    # render: it is not used for navigation.
    # walls cut at 1.2 m (cutaway view): at 2.5 m they hid the robot from the follow camera
    film = monde.replace(chr(10).join(murs), chr(10).join(blocs(1.2))).replace(personne_sdf() + chr(10), '')
    # cutaway view: no lintel, door at 1.5 m to keep the plate that the gripper pushes (1.32 m)
    film = film.replace(porte_sdf(H_MUR, 2.05), porte_sdf(1.2, 1.5))
    film = film.replace('<ambient>0.6 0.6 0.6 1</ambient>', '<ambient>0.62 0.62 0.65 1</ambient>')
    film = film.replace('<shadows>false</shadows>', '<shadows>true</shadows>')
    film = film.replace('<cast_shadows>false</cast_shadows>', '<cast_shadows>true</cast_shadows>')
    film = film.replace('<direction>-0.3 0.2 -1</direction>', '<direction>-0.5 0.35 -0.8</direction>')
    film = film.replace('<ambient>0.92 0.92 0.90 1</ambient><diffuse>0.92 0.92 0.90 1</diffuse>',
                        '<ambient>0.62 0.62 0.60 1</ambient><diffuse>0.95 0.95 0.93 1</diffuse>')
    plan = PAQUET.parent / 'results' / 'run31_reach_fixed' / 'plan.csv'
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
    # Version to explore live (run_interactive.sh, Gazebo and
    # RViz windows): real time, walls cut to see the robot from the free camera.
    vivant = monde.replace(f'<real_time_factor>{RTF}</real_time_factor>', '<real_time_factor>1.0</real_time_factor>')
    vivant = vivant.replace(chr(10).join(murs), chr(10).join(blocs(1.2))).replace(personne_sdf() + chr(10), '')
    vivant = vivant.replace(porte_sdf(H_MUR, 2.05), porte_sdf(1.2, 1.5))
    (PAQUET / 'worlds' / 'kenitra_live.sdf').write_text(vivant, encoding='utf-8', newline='\n')
    print(f'grid {nx} x {ny}; {int(bord.sum())} edge cells -> {len(rects)} wall blocks')


if __name__ == '__main__':
    main()
