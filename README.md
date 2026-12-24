# SLAM, Exploration and Autonomous Forklift Stacking on a Differential-Drive MBot

![C++](https://img.shields.io/badge/C%2B%2B-00599C?logo=cplusplus&logoColor=white)
![Python](https://img.shields.io/badge/Python-3-3776AB?logo=python&logoColor=white)
![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white)
![Hardware](https://img.shields.io/badge/Raspberry%20Pi%205%20%2B%20Pico-LiDAR%20%2B%20camera-C51A4A?logo=raspberrypi&logoColor=white)

A differential-drive robot that maps an unknown maze with its own particle-filter SLAM, explores it, patrols AprilTag checkpoints after being dropped at a random spot, and finds and stacks crates with a forklift.

**3rd of 11 teams in the AM section, 1,150 / 1,200 points** · ROB 550 Botlab, University of Michigan, Fall 2026 · team of 4 · **My part:** most of the software, from SLAM and exploration to the event missions and offline simulators ([details](#team)).

<p align="center">
  <img src="docs/media/demo.gif" alt="Overhead view of the warehouse maze: the MBot carries an AprilTag crate through a doorway and stacks it on the matching crate next to two finished stacks" width="480">
  <br><sub>Event 3 competition run on Dec 16, real robot, phone video sped up 6×. The robot carries a crate to its matching partner and stacks it.</sub>
</p>

## Competition result

Every event ran autonomously.

| Event | Task | Score |
|---|---|---|
| 1 · Accuracy + speed | Follow a fixed path while building a SLAM map, return to the start pose; then drive Start → End → Start as fast as possible | **300 / 300**; speed run **9.6 s** |
| 2 · Factory patrol | Explore and map, then visit four AprilTags in ID order. At Level 3 the robot is placed at a random spot and must localize itself on the saved map first | **500 / 500** at Level 3, all four tags in order, no teleop or RViz goals |
| 3 · Warehouse | Find AprilTag crates in a maze and stack each green crate on its matching red crate | **350 / 400**: 3 stacks plus 1 matching pair pushed together, fully autonomous |

## Highlights

<table>
  <tr>
    <td width="46%"><img src="docs/media/odom_dt_fix.png" alt="Ratio of odometry distance to integrated wheel speed per run: about 0.92 before the firmware fix and 0.99 to 1.00 after it" width="100%"></td>
    <td><b>A 7–9% odometry error that was a timing bug, not a wheel radius.</b><br>The robot overshot every long leg and hit a wall. The wheels measured 84 mm, as configured. The firmware computed wheel speeds with the measured loop time but integrated the pose with the nominal 10 ms, while the real loop was slower: the ratios below imply about 10.8–11.0 ms. Integrating with the measured dt moved the distance ratio from <b>0.91–0.93 (11 runs) to 0.99–1.00 (59 runs)</b>.</td>
  </tr>
  <tr>
    <td width="46%"><img src="docs/media/sim_replay.png" alt="Simulator replay of an Event 2 run on a recorded map: the robot's path through the maze, LiDAR rays and four AprilTag crates with their avoidance zones" width="100%"></td>
    <td><b>Simulators that break the code before the robot does.</b><br>I built offline simulators that run the real patrol and pick-and-stack logic on recorded maps, with LiDAR sampling, pose noise and motor lag fitted to our own bags (speed error 1.1–1.4% driving straight, 2.4–2.6% turning, on two independent bags). Replaying a crate collision from practice, starting from the recorded pose: without box avoidance the simulated robot hit the crate in <b>4 of 4</b> replays, and with it <b>8 of 8</b> replays dropped the unsafe viewpoint, picked a new one and returned home. For Event 3, trying one staging pose per crate face on 100 random simulated layouts raised completed pairs from <b>6 to 11</b>; we kept the simpler original on the robot because the gain was simulation-only.</td>
  </tr>
  <tr>
    <td width="46%"><img src="docs/media/slam_maps.png" alt="Three maps of the same maze: odometry-only at 5 cm, odometry-only at 2 cm, and tuned SLAM at 2 cm with thinner, single walls" width="100%"></td>
    <td><b>SLAM tuned by replay, not by eye.</b><br>We replayed one recording through our C++ SLAM 152 times and scored each setting on how well repeated wall hits lined up. In replay, the chosen setting moved the mean scan alignment error from <b>17.7 to 13.5 mm</b> and map F1 from <b>0.89 to 0.95</b>, and cut dropped scans from 27% to 0.3%. With 250 particles, total processing averages 124 ms per scan on the Pi, inside the 137 ms between scans. That real-time replay on the Pi still lost 3.4% of scans, including those at the start and end of playback.</td>
  </tr>
  <tr>
    <td width="46%"><img src="docs/media/warehouse_survey.png" alt="Event 3 survey map with eight crates, their AprilTag IDs and face directions, and a table of positions" width="100%"></td>
    <td><b>Survey first, then stack.</b><br>For Event 3 the robot explores the warehouse, records every crate face it sees from several viewpoints, and only confirms a crate after three consistent sightings. Before it drives to a pickup, it checks on a private copy of the map that the loaded robot, which is wider with a crate on the forks, can still reach the drop-off.</td>
  </tr>
</table>

## System overview

```mermaid
flowchart LR
    subgraph PICO["Pico firmware"]
        ENC["Encoders + IMU"]
        PID["Wheel speed control<br/>feedforward + PD"]
    end

    subgraph PI["Raspberry Pi 5 (ROS 2)"]
        GO["Gyro-fused odometry"]
        SLAM["Particle-filter SLAM<br/>+ occupancy grid"]
        LOC["Global localization<br/>(Level 3 recovery)"]
        PLAN["A* planner<br/>+ clearance smoothing"]
        EXP["Frontier explorer"]
        TAG["AprilTag mapper"]
        MIS["Event missions<br/>patrol / pick and stack"]
        CTRL["Waypoint controller"]
    end

    LIFT["Forklift servo<br/>(teammates' mechanism)"]

    ENC --> GO --> SLAM --> PLAN
    LOC --> SLAM
    EXP --> PLAN
    TAG --> MIS --> PLAN --> CTRL --> PID
    MIS --> LIFT
```

Every event uses the same stack, running on a Raspberry Pi 5 with a Pico for wheel control, a 2D LiDAR and a camera. The Pico closes the wheel-speed loop and publishes wheel odometry and the IMU. On the Pi, gyro-fused odometry feeds SLAM, A* plans on the SLAM map, and a rotate-translate-rotate controller drives the waypoints. The events differ only in the mission node on top: a fixed route for Event 1, exploration plus a tag patrol for Event 2, and a survey plus pick-and-stack for Event 3.

## Design decisions and lessons

### Take heading from the gyro and distance from the wheels
<p align="center">
  <img src="docs/media/gyro_vs_odom.png" alt="Left: net rotation on five closed-loop Event 1 runs, gyro near 360 degrees and wheel odometry 384 to 389 degrees. Right: end-of-run heading gap to the gyro over 37 practice runs, large for wheel odometry and small for SLAM" width="640">
</p>

On the Event 1 loop the true net rotation is 360°. Across five runs the gyro read **360.0–362.9°** and the wheels read **383.8–389.3°**, and over 37 recorded practice runs of the events the wheels over-counted rotation by a median of about 6% (the report calls these competition runs). By the end of a run the wheel heading was a median of **29.4°** away from the gyro, and the SLAM heading **2.8°**. Wall contacts made it worse: in one run the wheel heading went 23–28° wrong within 2 s while the gyro stayed within 5° of the walls. A small node now combines wheel distance with gyro heading and re-learns the gyro bias whenever the robot stands still. SLAM and the controller both run on this estimate, and nothing that used the old odometry frame had to change.

### Record every run, analyze every run
Each run saves a bag, the exact code diff and a one-line ledger entry, and a script turns the bag into a report with automatic flags such as contact, SLAM lag, scan gaps and odometry-versus-gyro drift. Over the project that came to 117 recorded runs. The 7–9% distance error above and the SLAM latency below were both found this way, from numbers rather than from watching the robot.

### Steer on a fresh pose, correct drift later
In our first SLAM-driven run the robot rotated back and forth for 70 of 100 seconds and then hit a wall. SLAM itself was accurate. The problem was latency: each scan took about 150 ms to process, longer than the 133 ms between scans, so scans queued up and every map correction was published about 0.9 s late. The controller was steering on a pose almost a second old. We now process only the newest scan and build the pose from the latest map correction times the current odometry. SLAM lag fell from **0.9–1.6 s to about 0.19 s** median, and late corrections only delay the drift fix instead of the steering.

### Call a cell free when the planner would
The starter explorer treated a cell as free only at occupancy 0, which our probabilistic map almost never produces, so it found no frontiers. A first threshold of 15 failed on the robot: the explorer declared the maze finished at 91 s with the upper half never visited, because cells at the edge of the seen area, which the LiDAR hits the fewest times, sit at occupancy 20–45. Using the planner's own threshold of 50 means every known cell is either free or wall, and the explorer can no longer stop where the planner could still drive.

### Keep A*'s clearance when smoothing
Shortcutting between A* waypoints let the robot hug walls, and it hit one. A shortcut is now accepted only if it keeps the clearance of the section it replaces, minus 2 cm, and never less than 15 cm. On a recorded return through the maze the planned path never came closer than **21 cm** to a wall cell, against the 12 cm robot radius. The driven path came within 19 cm, and the robot finished 5.1 cm from its start by its own SLAM estimate.

### Use the tags to recover, the LiDAR to refine
For Level 3 of Event 2 the robot starts at an unknown spot in a maze whose corridors look alike. A global particle filter samples poses in free space and scores them against the first scan. The first known AprilTag seen within 1 m gives a direct pose estimate, which is handed to the particle filter as an initial pose so the LiDAR can refine it. The robot completed the Level 3 patrol on competition day.

### Leave room for the forks
My teammates' forklift lifts a carriage with one servo, an 18-tooth pinion and a fixed rack. Two things limited stacking. Without ballast the robot pitched forward too far to stack, so a **200 g counterweight** now sits 87 mm behind the axle. And with a 5 mm sideways offset the fork tips still enter the slots, but the wider roots catch because they have only **3.25 mm** of clearance on each side. Lining up for a pickup therefore has to be far more precise than driving the maze.

## Limitations and next steps

- **No ground truth.** Pose errors in this README are SLAM estimates. We had no motion capture or other external reference.
- **Wheel rotation still over-reads about 6%.** The gyro covers heading, but the wheel-base constant was never re-tuned after the timing fix.
- **The loaded robot is wide.** With a crate on the forks the robot needs much more room than when empty, so some pickups are rejected before the robot moves.
- **Event 3 lost 50 points** on the fourth pair, which was pushed against its partner but not stacked.
- **Next steps:** re-tune the wheel base against the gyro, add a check that rejects a tag-based pose seed if the first scans disagree, and measure accuracy against an external reference.

## Videos

**Event 3 competition run, overhead (Dec 16, sped up 8×).** The robot surveys the maze, then picks and stacks crates one pair at a time.

https://github.com/user-attachments/assets/80b314b6-f78e-4792-a9ba-32193f5798ec

**Forklift pickup test (Dec 13, real time).** The robot lines up with an odd-numbered tag on the crate's slotted face, slides the forks in and lifts.

https://github.com/user-attachments/assets/4b33c7ef-d6c5-4236-9c63-2cdf49eded56

**Event 1 speed run (Dec 12, real time).** Start → End → Start on the course.

https://github.com/user-attachments/assets/715931ea-246e-4637-9074-e4d81f976e9f

**Checkpoint 3 maze run (Dec 1, sped up 3×).**

https://github.com/user-attachments/assets/4d598ffb-ce52-4784-b838-41c59324c8ca

## Report

The team's final report (14 pages) is in [`report/botlab_report.pdf`](report/botlab_report.pdf). It covers wheel control, the motion and sensor models, SLAM tuning, planning, exploration, initial localization, and the forklift with its drawings and parts list. It does not cover the firmware timing fix, the SLAM latency fix, the event missions or the simulators; those numbers come from our run logs and simulator tests.

## Code

The source code is not public because this is a course project. It is available to reviewers on request.

## Team

Hsiang-Yu (Rich) Kung · Tim William Bense · YuTang Huang · Pranav Jha.

**My part:** I did most of the team's software work and built most of the autonomy stack the robot ran in competition: the gyro-fused odometry and the firmware timing fix, SLAM tuning, A* smoothing and frontier exploration, global localization, the AprilTag patrol, the Event 3 survey and pick-and-stack mission, and offline simulators for Events 2 and 3. My teammates shared the checkpoint work, contributed to the events, and designed and built the forklift mechanism and its servo drive.

Thanks to the ROB 550 course staff for the MBot hardware, the firmware and ROS starter code, and the competition arenas.
