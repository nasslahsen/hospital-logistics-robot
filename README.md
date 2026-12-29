<div align="center">

<img src="docs/icon.svg" width="88" alt="">

# Hospital logistics robot

A robot that carries samples from the delivery room to the laboratory.<br>
Sized in MATLAB, tested in ROS 2 on a real hospital floor plan.

**[Open it in your browser](https://hospital-robot.oumayma.workers.dev)** · **[See how it was sized](https://hospital-robot.oumayma.workers.dev/design)** · [Français](https://hospital-robot.oumayma.workers.dev/?lang=fr)

<p>
<img src="https://img.shields.io/badge/Python-0F7F8A?logo=python&amp;logoColor=white" alt="Python">
<img src="https://img.shields.io/badge/MATLAB-0F7F8A" alt="MATLAB">
<img src="https://img.shields.io/badge/ROS_2-0F7F8A?logo=ros&amp;logoColor=white" alt="ROS 2">
<img src="https://img.shields.io/badge/Gazebo-0F7F8A?logo=gazebo&amp;logoColor=white" alt="Gazebo">
<img src="https://img.shields.io/badge/Nav2-0F7F8A" alt="Nav2">
<img src="https://img.shields.io/badge/Ubuntu-0F7F8A?logo=ubuntu&amp;logoColor=white" alt="Ubuntu">
<img src="https://img.shields.io/badge/Three.js-0F7F8A?logo=threedotjs&amp;logoColor=white" alt="Three.js">
<img src="https://img.shields.io/badge/Cloudflare-0F7F8A?logo=cloudflare&amp;logoColor=white" alt="Cloudflare">
</p>

</div>

<a href="https://hospital-robot.oumayma.workers.dev"><img src="docs/images/demo.webp" width="100%" alt="The simulated trip in 3D: the robot leaves the delivery room, takes the corridors, follows the laboratory door with its arm, drives through, and the map shows the whole route"></a>

In a hospital, someone often has to walk a blood sample from one end of the building to the other. We
designed a robot to make that trip, including the door on the way. The film shows one of our measured runs.

> [!NOTE]
> We only built the robot in simulation. There is no real one.

## The robot

<img src="docs/images/robot.webp" width="100%" alt="Four views of the robot: it waves its arm, turns its face, shows its drawers, and its base turns around">

We modelled it ourselves, with the joints, wheels and sensors that the simulation needs. From left to
right:

| Part | What it does |
|:--|:--|
| Arm | Four joints, long enough to follow a door as it opens |
| Face and tablet | Show people that it is active and where it is going |
| Drawers | Lock with a badge. One hides a box kept at 2 to 8 °C |
| Base | Two driving wheels, a suspension, and two safety lidars that see all around |

## A trip on the hospital's floor plan

<img src="docs/images/trip.webp" width="100%" alt="The final run seen from above. The robot leaves the delivery room, takes the corridors, opens the door and reaches the laboratory after 30 metres and 2 minutes 25 seconds">

This is the mother and child wing of the Al Idrissi hospital in Kenitra, Morocco. The robot plans its
route on the map, then drives at 0.4 m/s in the corridors and 0.3 m/s in care areas. At the door, the
front lidar measures the distance, and the door turns on command, in step with the arm.

The final run, number 31:

| Measure | Result | Limit |
|:--|:--|:--|
| Trip | 30.1 m in 145 s | 10 min |
| Highest acceleration | 0.21 m/s² | 0.3 m/s² |
| Smallest gap to a wall | 0.27 m | no contact |
| Arm reach at the door | 0.89 m | 0.96 m |

Ten door openings in a row passed without contact, with 9.5 cm to spare at the tightest point
([results](09_simulation-ros2/resultats/campagne_porte)).

## Finding its position

<img src="docs/images/position.webp" width="100%" alt="The same trip with one wheel 1% too large. With its lidar, the robot is 16 centimetres off at the end. Counting on the wheels alone, it would be 7.5 metres off">

The robot compares what its front lidar sees with the map. In this test (run 33), one wheel is 1% larger than
the robot thinks. If it only counted wheel turns, it would end up 7.5 m off, on the pink path. With the
lidar, it knows its position to within 25 cm all the way, and it reaches the laboratory. The lit walls
show what the lidars can reach, computed from the floor plan.

## How it works

```mermaid
flowchart LR
    A[MATLAB<br>motors, brakes, suspension] --> B[Robot model<br>Xacro]
    C[Hospital floor plan] --> D[Map]
    B --> E[Gazebo<br>simulated hospital]
    D --> E
    E <--> F[ROS 2 and Nav2<br>locate, plan, drive]
    F --> G[Arm<br>inverse kinematics]
```

MATLAB gives the size of the motors, brakes and suspension, and the simulation tests them in the hospital.
[Move the sliders](https://hospital-robot.oumayma.workers.dev/design) to see how the slope, the load or the speed changes each part.
[See the simulation notes](09_simulation-ros2/LISEZMOI.md), in French.

| Part | Made with |
|:--|:--|
| Languages | Python, MATLAB, Bash, JavaScript |
| Sizing | MATLAB R2024b: motion, suspension, motors, braking, thermal box |
| Simulation | ROS 2 Jazzy, Gazebo Harmonic, RViz |
| Navigation | Nav2: A* planner, regulated pure pursuit, AMCL localization |
| Robot and arm | Xacro model, inverse kinematics in Python |
| Analysis | NumPy, SciPy, Matplotlib, OpenCV |
| Website | HTML and Three.js, hosted on Cloudflare |
| Tests | pytest, GitHub Actions |

## Is it correct?

| Tested in simulation | Result |
|:--|:--|
| The whole trip | Done, within every limit above, and [again with the new guard](09_simulation-ros2/resultats/essai35_sortie_droite) |
| Ten door openings in a row | [10 of 10](09_simulation-ros2/resultats/campagne_porte) without contact |
| Door openings with the new guard | [4 of 4](09_simulation-ros2/resultats/campagne_porte_garde) without contact, a fifth cut short by the time limit |
| A person crossing in front, first setting (the one in the project report) | [1 of 15](09_simulation-ros2/resultats/campagne_personne/avant), with one contact |
| A person crossing in front, with the new guard | 21 of 21 without contact, in two series ([12](09_simulation-ros2/resultats/campagne_personne/apres) and [9](09_simulation-ros2/resultats/campagne_personne/apres_2)) |

The first stop zone was too short. The robot now compares its lidars with the map of the walls, and stops
for anything unknown in the band it is about to sweep, 1.8 m ahead or more.

This does not make it safe around real people yet: the test has one simulated person, always at the same
spot and at 0.4 m/s. When that person steps in 0.6 m ahead, the robot brakes at up to 1 m/s², harder than
the 0.3 m/s² planned for the samples, and once stopped 9 cm away.

What the simulation does not settle:

- The door turns on command. We checked the reach and the space, but not the force needed to push a real
  door.
- The open door passes 13 cm from the rear lidar, so its safety zone would have to shrink there.
- The jerk peaks at 1.2 m/s³, above the 0.5 m/s³ planned in MATLAB, because Nav2 does not limit it.
- There is no real wheel slip.

Automatic tests score the saved door and person runs again, and check that the arm reaches its target.
They also check that the website's live figures give the same numbers as MATLAB.

## Run it yourself

The simulation needs Ubuntu 24.04 with ROS 2 Jazzy, Gazebo Harmonic and Nav2:

```bash
git clone https://github.com/nasslahsen/hospital-logistics-robot.git
cd hospital-logistics-robot/09_simulation-ros2
bash lancer_interactif.sh mission
```

Gazebo and RViz open, and the robot does the whole trip by itself.

<details>
<summary>Measured run, MATLAB scripts and tests</summary>

For a run without windows that saves its measurements in `resultats/nominal`:

```bash
bash lancer_mission.sh nominal
```

For the sizing, open `03_matlab/` in MATLAB R2024b:

```matlab
motorisation      % motors and wheels
distance_arret    % stopping distance and lidar safety fields
```

The tests need Python only, not ROS:

```bash
pip install numpy pillow pytest
python -m pytest tests
```

</details>

## Project structure

| Folder | Content |
|:--|:--|
| `03_matlab/` | Sizing scripts and the floor plan |
| `05_ma-partie_T1-T2/` | Results written by the MATLAB scripts |
| `06_rapport-final/` | The figures of the report |
| `07_presentation/` | A video of the planned route |
| `09_simulation-ros2/` | The ROS 2 package, launch scripts and results |
| `tests/` | Automatic tests |
| `docs/` | The simulation website |

The code comments are in French.

## Credits

Made by **Oumayma Nasslahsen**, **Nourelhouda El Assali** and **Aya Ismaayl**, biomedical engineering
students at the École Supérieure Mohammed VI d’Ingénieurs en Sciences de la Santé, Rabat. Supervised
by **Pr. Hasnaa El Hansali**.

The floor plan comes from a JICA study of the hospital published in 2006.
