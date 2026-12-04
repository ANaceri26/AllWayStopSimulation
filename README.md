# All-Way Stop Simulation

MATLAB simulation of autonomous cars negotiating a four-way stop. Each car follows the same right-of-way rules, and every scenario is checked automatically for collisions, rule violations and gridlock.

![demo](demo.gif)

## Requirements

MATLAB R2024a, no toolboxes. `view_in_drivingScenario` is optional and needs Automated Driving Toolbox. The 3-D replay needs RoadRunner + RoadRunner Scenario (see below).

## Usage

```matlab
run_demo                       % pick a scenario from a list
run_demo('queue', '3d')        % 12 cars, mixed turns, 3-D view
run_all_tests                  % PASS/FAIL table for every scenario
runtests('AllWayStopTest')     % same checks as unit tests
run_montecarlo                 % delay vs traffic volume and sensor quality
demo_nn_surrogate              % neural network trained to predict intersection delay
aws_export_roadrunner('all')   % RoadRunner replay files for every scenario
```

## Scenarios

| Name | What it tests |
|---|---|
| `single` | full stop, dwell, go |
| `fifo` | first to stop goes first |
| `tie_right` | simultaneous stop, car on the right goes first |
| `head_on_left` | head-on tie, left turn yields |
| `concurrent` | non-conflicting movements share the intersection |
| `deadlock4` | four simultaneous arrivals, patience timer breaks the tie |
| `queue` | three cars per approach |
| `pedestrian` | pedestrian enters the crosswalk mid-turn |
| `runner` | human driver runs the sign, AVs hold |
| `false_start` | noisy sensors, two cars start together and one backs off |
| `rush_hour` | random traffic |

## Decision rules

Every 50 ms each car:

1. Stops at the line and waits `P.dwell`
2. Won't enter while a conflicting car is in the intersection
3. Won't enter if a conflicting car is approaching too fast to stop
4. Won't enter if a pedestrian is on, or about to be on, its path
5. Goes in stop order, ties go to the car on the right, head-on ties make the left turn yield
6. Breaks four-way deadlocks with a patience timer

Conflicts between movements are computed from path geometry. Each car also has an emergency braking layer for anything on its path.

`P.v2x = true` means cars share exact stop times. With `false`, each car estimates the others from noisy sensors (`P.sensorSigma`).

## Custom scenario

```matlab
P = aws_params();
cars(1) = struct('approach', 0, 'turn', 'L', 'tSpawn', 0.0, 'dStart', 40, 'type', 'av');
cars(2) = struct('approach', 2, 'turn', 'S', 'tSpawn', 0.5, 'dStart', 40, 'type', 'av');
cars(3) = struct('approach', 1, 'turn', 'R', 'tSpawn', 1.0, 'dStart', 40, 'type', 'runner');
R = aws_simulate(P, cars, []);
aws_play(R, struct('view', '3d'));
aws_report(R);
```

`approach`: 0 South, 1 East, 2 North, 3 West.

## 3-D replay in RoadRunner

Plays a MATLAB run back in RoadRunner as recorded trajectories. The decisions are still made in MATLAB; RoadRunner only draws them.

```matlab
aws_export_roadrunner('queue')     % or 'pedestrian', 'runner', ..., 'all'
```

This writes `roadrunner/<scenario>/`:

| File | Contents |
|---|---|
| `intersection.xodr` | four-way stop, one lane each way, stop signs, crosswalks (OpenDRIVE 1.4) |
| `car01.csv` ... `ped01.csv` | `time,x,y,z,yaw,pitch,roll` per step (s, m, rad), vehicle centre |
| `actors.csv` | which file is which actor, its kind and colour |
| `replay_info.txt` | entry order, minimum separation, duration |

Each CSV covers the whole run. Before a car appears and after it leaves, it waits off-stage at x >= 1000 m. Cars are 4.5 x 1.8 m in MATLAB. If RoadRunner's car model is positioned from the rear axle, pass the offset: `aws_export_roadrunner('queue', '', 1.4)`.

**Automatic import** (needs Automated Driving Toolbox):

```matlab
rr = import_aws_roadrunner('C:\Users\uwinrover\Documents\Projects\DrivingSims3D\RoadRunner', 'C:\Program Files\RoadRunner\R2026b\roadrunner', 'queue');
```

**Manual import:** in Scene Editing, File > Import > OpenDRIVE `intersection.xodr` (keep the original coordinates). In Scenario Editing, import each CSV as CSV Trajectory. For `ped01.csv`, change the actor's asset to a pedestrian (Citizen_Male).

`roadrunner/make_intersection_xodr.py` regenerates the road and checks that every car path stays on the asphalt (Python 3, standard library only).
