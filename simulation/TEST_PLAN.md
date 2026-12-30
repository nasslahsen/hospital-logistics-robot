# Test protocol of the robot in the simulation

The criteria are set before the tests. Each test is scored with the true position from Gazebo, which the
robot never uses to move. A failed test stays in `results/` and counts in the total.

| Series | What is done | Repetitions | Criterion |
|---|---|---|---|
| A. Tour | Delivery room, then recovery room (44.0, 22.0), surgery entrance (47.0, 17.6), expectant mothers (30.0, 10.0), waiting hall (11.0, 16.5), and finally the laboratory (40.05, 2.15) with the door | 1 tour of 5 stops, done again 2 times | stop less than 0.25 m from the goal, no contact, E1 ≤ 0.3 m/s² |
| B. Wrong start | The position given to the robot is wrong by 0.5 to 1.0 m and 0 to 20°; it turns on the spot, then drives 3 m | 6 different starts | final error below 0.15 m and 3° |
| C. Person in the way | A person (0.40 m cylinder) steps into the corridor in front of the robot at 0.4 m/s, 1.5 m, 1.0 m and 0.6 m ahead, stays 5 s, then leaves | 5 per distance | no contact, robot at a standstill while the person is there, trip resumed afterwards |
| D. Door | The robot opens the door, drives through, comes back, and starts again | 10 | door opened without contact, reach of the arm ≤ 0.96 m |

What is measured:

- A: distance to the goal and localization error at each stop, duration, distance, acceleration, jerk, gap to the walls.
- B: position and heading error before and after, duration and distance to find itself again.
- C: time between the person entering the zone and the stop, distance driven, smallest gap, time before moving again. To compare with the stopping distance computed by `matlab/stopping_distance.m`.
- D: error of the estimated pose, reach of the arm, gap to the door, duration; mean, standard deviation and worst case.

The duration of the tour is compared with the 45 min for which the box stays cold (`matlab/thermal_budget.m`).

Not planned: objects picked up by the arm and drawers opening, which the model does not include.

The method (short tests, ground truth kept for scoring, limits stated) is inspired by the
[AIBOMED](https://aibomech.com/projects/medical-disinfection-robot/) page by Basheer Al-Tawil.
