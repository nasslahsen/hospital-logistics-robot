# ROS 2 simulation of the hospital robot

The trip from the delivery room to the laboratory of the hospital in Kenitra, simulated with
**ROS 2 Jazzy**, **Gazebo Harmonic** and **Nav2**. The robot has the values of the project report
(0.70 × 0.70 m footprint, 150 mm wheels, 0.50 m track, 130 kg, two 275° lidars at two opposite
corners). The floor plan is the one in `matlab/map/`.

## Result (run 31, `results/run31_reach_fixed/`)

The robot leaves the delivery room and stops in front of the swing door of the laboratory corridor. Its
arm follows the door, which opens on command. The robot drives through, then finishes the mission with Nav2.
At the door it only uses its own sensors: the front lidar gives the distance and the heading to the closed door,
AMCL gives the sideways position, and odometry takes over during the passage. The true pose from Gazebo
is only used to measure the errors.

| Measure | Value | Requirement |
|---|---|---|
| Outcome | mission succeeded, goal reached within 0.20 m | |
| Distance driven / A* plans (two legs) | 30.06 m / 30.46 m | |
| Duration (simulated time) | 145 s, including 41.2 s for the door | E3 ≤ 10 min |
| Distance to the planned path | RMS 0.19 m, max 0.64 m at the first turn (A* plan not smoothed) | |
| Acceleration of the load (norm, forward + sideways) | max 0.211 m/s², never above 0.3 | E1 ≤ 0.3 m/s² |
| Forward jerk (acceleration averaged over 0.2 s) | max 1.2 m/s³ (not limited by Nav2) | 0.5 m/s³ in chapter 3 |
| Highest speed in the 0.3 / 0.4 zones | 0.30 / 0.40 m/s | limit of the zone |
| Smallest gap between footprint and obstacle | 0.27 m, no contact. The open door is 0.13 m from the rear lidar at 0.19 m/s, inside its protection field (0.17 m): the field has to shrink near the door | |
| Localization (AMCL, distance to the ground truth) | mean 0.07 m, max 0.21 m | |
| Estimated pose at the door (lidar + AMCL) | 4.8 cm sideways error, distance and heading exact | |
| Arm: reach used | 0.89 m of 0.96 m | |

**Run 33** (`results/run33_radius1pc_new_robot/`, `bash run_mission.sh run33_radius1pc_new_robot false 0.01`):
same settings, with a right wheel 1% larger than odometry thinks (test 3 of the report). The mission
succeeded. Odometry alone would drift by 7.5 m (integrated from the log; 0.8 m without the radius error,
due to the sampling step). AMCL stays within 0.09 m on average and 0.25 m at most. Highest
acceleration 0.202 m/s², arm at 0.91 m.

Figure of the report: `figures/29_ros2-simulation.pdf` (drawn by `analysis.py` with the report's plotting
style, which is not in this repository). Film: `docs/film.mp4`, on the project's website (run 31
replayed; the line on the floor is the path planned in an earlier run). Run 20 (`results/run20_final/`, without
door or arm: 30.0 m in 77 s, 0.274 m/s² at most) remains the reference for the trip alone.

## Run it

In Ubuntu 24.04 (WSL works) with ROS 2 Jazzy. The scripts link the package into `~/ros2_ws/src`. If ROS is
not in `/opt/ros/jazzy`, give its path: `ROS_PREFIX=... bash run_mission.sh nominal`.

```bash
bash run_mission.sh nominal              # simulation, Nav2 and mission; outputs in results/nominal
bash run_film.sh run31_reach_fixed 25    # film replayed with shadows and the follow camera
python hospital_robot_sim/scripts/analysis.py run31_reach_fixed   # summary of a run, no ROS needed
python hospital_robot_sim/scripts/generate_world.py               # maps and worlds, no ROS needed
```

### Watch and drive the simulation live

```bash
bash run_interactive.sh            # Gazebo and RViz windows
bash run_interactive.sh mission    # same, and the whole mission runs by itself
```

On Windows 11 the windows open through WSLg. Its software rendering runs Gazebo at about 20% of real time,
so the mission takes around ten minutes on screen. On 14 December, a run in `mission` mode succeeded: the arm
opened the door in 39.6 s, and the trip took 140.6 simulated seconds.

In RViz, the **Nav2 Goal** button followed by a click and drag on the map sends the robot where you want
(the drag gives the heading). You see the planned path, the costmaps and both lidar scans. In Gazebo you can
move an object, or drop a box in front of the robot and watch it drive around. This mode is set for real time
(world `kenitra_live.sdf`, Nav2 smoother tuned for 1 ×), while the measured runs use 0.35 × so
that the acceleration is exact.

`run_mission.sh` first stops any simulation still running (and removes the FastDDS locks in `/dev/shm`),
builds the package, starts Gazebo, waits for odometry, then starts Nav2 and `mission.py`.

## Files

| File | Role |
|---|---|
| `scripts/generate_world.py` | Nav2 map (thin walls, laboratory partition), speed zone mask, Gazebo worlds `kenitra.sdf`, `kenitra_film.sdf` and `kenitra_live.sdf`, swing door of the laboratory |
| `scripts/generate_robot.py` | the meshes of the robot |
| `scripts/configure_nav2.py` | writes `config/nav2_params.yaml` from Nav2's default parameters |
| `scripts/mission.py` | stop at the door, opening by the arm (inverse kinematics), then the laboratory goal; 20 Hz log (`run_log.csv`, `plan.csv`, `summary.txt`) |
| `scripts/person_guard.py` | gentle stop and wait in front of a person, between the velocity smoother and the collision monitor |
| `scripts/trials.py` | the test series of [TEST_PLAN.md](TEST_PLAN.md), and their scoring |
| `scripts/analysis.py` | numbers of a run, and figure 29 |
| `scripts/replay.py` | film: puts the robot back pose by pose and films it with the follow camera |
| `scripts/check_scan.py` | lidar compared with the map at a known pose (`results/lidar_check/`) |
| `scripts/check_dh.py` | DH table of the arm compared with the simulated robot over 2,000 poses; needs numpy, not ROS |
| `urdf/robot.urdf.xacro` | robot with a 4-axis arm (yaw, shoulder, elbow, wrist, 0.48 m segments, gripper); the follow camera only exists with `follow_camera:=true` (film) |
| `run_interactive.sh` | live simulation with Gazebo and RViz |

### Names in the recorded data

The runs were recorded with French names, and they are kept so that the logs stay as measured. The code reads
and writes the same names.

| Name | Meaning |
|---|---|
| `/scan_avant`, `/scan_arriere` | front and rear lidar |
| `/bras/lacet`, `/bras/epaule`, `/bras/coude`, `/bras/poignet` | arm: yaw, shoulder, elbow, wrist |
| `/porte/angle`, `/personne/x` | door angle, position of the person |
| `/verite_terrain` | ground truth |
| `d_avant`, `d_arriere`, `limite`, `porte` | columns of `run_log.csv`: front and rear distance, speed limit, door angle |
| `reussi`, `ecart_min_m`, `distance_arret_m`, `marge_battant_m` | columns of `results.csv`: passed, smallest gap, stopping distance, gap to the door |

## Settings, and why

- **A\* planner (Smac 2D)**: NavFn failed near the walls.
- **Regulated Pure Pursuit**, 1 m/s, lookahead proportional to the speed.
- **Speed zones** (Nav2's speed filter, mask `maps/speed_zones.pgm`): 30% in the care areas and around the
  laboratory, 40% in the turns and on the approach to the laboratory. At 1 m/s in the laboratory turn, the sideways
  acceleration reached 0.75 m/s² (run 15); at 0.4 m/s, v²/R ≈ 0.2 m/s². Nav2 reads a copy of the mask
  (`speed_zones_nav.pgm`) where each slow zone starts 0.4 m earlier, so the robot has already slowed down when it
  enters. The analysis checks the speeds on the exact zones (`speed_zones.pgm`).
- **Velocity smoother** at 0.12 m/s²: with the sideways part in turns (0.2 at most), the norm stays below
  0.3 m/s², even when Gazebo drops below 0.35 × for a moment (run 24: 0.35 m/s² with 0.20; run 27:
  0.33 m/s² at the start with 0.15).
- **Measured acceleration**: from the log resampled at 0.01 s, then averaged over 0.2 s. The log does not have a
  constant step, and two close samples gave a false peak (run 26: 0.32 instead of 0.17 m/s² on a
  regular ramp).
- **Door**: Nav2 stops within 0.10 m. The robot then lines up with the door within 1.5 cm, measured with the
  front lidar (a line fitted to the points ahead), because the arm only has 4 cm of reach to spare. After the
  door, the costmaps are cleared: the moving door left ghost obstacles in them (run 21).
- **Movement of the door**: it follows an angle command (`/porte/angle`) in step with the arm. The test checks
  the reach of the arm and the passage of the footprint, not the force needed to push.
- **Simulation fixed at 0.35 × real time**: Nav2's smoother counts in real time, so its limits are multiplied by
  0.35. At 0.5, Gazebo did not always keep up and the acceleration rose to 0.46 m/s².
- **Map with thin walls** (0.3 m): with solid walls, AMCL placed the robot inside the wall at the end of the
  laboratory corridor (drift of 1.3 to 2.5 m).
- **Speed filter in the local costmap**: it only publishes the limit when it changes. In the global costmap, the
  first message left before the controller had subscribed.
- **Stop zone** of the collision monitor (original setting), 5 cm around the 0.70 m robot, so 4 cm around the
  0.72 m Nav2 footprint: too short in front of a person (`results/person_series/before/`, 1 passed out of 15). It
  stays as a last resort, behind the guard below.
- **Guard for people** (`person_guard.py`): a point seen by a lidar and missing from the map of the walls is an
  unknown obstacle. If it is in the band the robot is about to sweep (1.8 m at least, longer at higher speed), the
  robot stops with just enough deceleration, no longer turns, and moves again once the band has been
  free for 1 s. After 15 s without movement, the obstacle is taken for an object and Nav2 drives around it. Nav2
  waits in the meantime (`failure_tolerance` 30 s, `movement_time_allowance` 40 s).

A person crossing, same protocol ([TEST_PLAN.md](TEST_PLAN.md), series C):

| Person at | Before (setting of the report) | With the guard | Smallest gap with the guard | Highest acceleration with the guard |
|---|---|---|---|---|
| 1.5 m | 0 of 5, one contact | 8 of 8 | 0.68 to 1.05 m | 0.23 m/s² |
| 1.0 m | 1 of 5 | 8 of 8 | 0.24 to 0.52 m | 0.34 m/s² |
| 0.6 m | 0 of 5 | 5 of 5 | 0.09 to 0.28 m | 0.99 m/s² |

The series was planned for 15 crossings. The computer restarted during the 13th: the 12 finished ones are kept
(`person_series/after/`), and 9 more were done afterwards with the same settings (`person_series/after_2/`). None
was left out. At 0.6 m, stopping takes more than the 0.3 m/s² of requirement E1: the person comes before the
samples.

## History of the runs (`results/`)

Only the runs from number 20 that the project still uses are kept in the folder.

| Run | Outcome | What it taught |
|---|---|---|
| 7 | stopped at 25 m | sideways drift of AMCL, 1.26 m |
| 8 | stopped 3.5 m from the goal | approach zone of the monitor: jolts at 4.8 m/s² |
| 9 | 1.86 m from the goal | twin corridor 2.3 m away: AMCL picks the wrong corridor |
| 11, 12 | 0.61 m / 3.0 m from the goal | solid walls in the map: AMCL inside the wall |
| 13, 14 | passed | speed filter not working (1 m/s in care areas) |
| 15 | passed | 0.3 / 1 m/s respected; 0.75 m/s² sideways in a turn |
| 16, 17 | stuck | regulation by curvature (min R 3.4 m): stuck at the doors |
| 18, 19 | passed | turn zones; highest norm 0.95, then 0.40 m/s² |
| 20 | passed | highest norm 0.274 m/s², E1 met over the whole trip (without the door) |
| 21 | door opened, then stuck | door marked in the costmaps; arm 6 cm too short |
| 22 | passed | lining up and clearing the costmaps; but 1 m/s up to the door: 1.7 m/s² when braking |
| 23 | passed | approach at 40%; 1 m without a limit is left between the turns (0.49 m/s²) |
| 24 | passed | zones start earlier: speeds respected; Gazebo slowed down: 0.35 m/s² |
| 25 | not started | mission stuck waiting for Nav2 (ROS discovery), started again |
| 26 | passed | door opened by the arm, 0.285 m/s²; lined up on Gazebo's true pose |
| 27 | passed | door on the estimated pose (lidar + AMCL, 6.8 cm); Gazebo slow at the start: 0.33 m/s² |
| 28 | passed | right wheel +1%: AMCL 8 / 25 cm, 0.216 m/s² |
| 29 | passed | door on the estimated pose, smoother at 0.12 m/s²: 0.236 m/s², E1 met |
| 30 | passed, arm out of reach | new robot, arm on the left: 0.98 m asked of 0.96 m |
| **31** | **passed** | **the gripper slides along the door later: 0.89 m, 0.211 m/s², E1 met** |
| 32 | stuck 0.40 m from the goal | right wheel +1%; speed limit map not loaded: 1 m/s everywhere. The launch script now checks it |
| 33 | passed | run 32 done again: AMCL 9 / 25 cm, 0.202 m/s² |
| 34 | stuck after the door | guard added; estimated pose wrong by 11 cm: Nav2 turns against the open door, corner 7 cm away |
| 35 | passed | after the door, 1.1 m straight on before Nav2 takes over again: 150.7 s, 0.227 m/s², door 11 cm away at the closest |

Limits: simulation only (no real wheel slip). The person is a cylinder that always crosses at the same spot,
at 0.4 m/s. A person right against a wall (less than 0.25 m) or in front of the laboratory door is only
seen by the collision monitor, not by the guard.
