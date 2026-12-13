# Who goes first at a four-way stop?

Three cars approach the intersection. One driver starts turning right as a pedestrian steps into the crossing. Watch the turning car slow down, then finish its turn after the pedestrian clears its path.

[![A pedestrian crossing in front of a turning car in RoadRunner](previews/crossing.png)](previews/PedestrianCrossing.mp4)

**[Watch the 1080p RoadRunner video](previews/PedestrianCrossing.mp4)** | [See the full crossing from above](previews/pedestrian.gif)

The video follows the turning car for 10 seconds. The overhead animation shows all 26.8 seconds, including the approach. If GitHub opens a file page, select **Download raw file** to play the MP4.

[Watch the 12-car queue](previews/queue.gif) | [Watch a car run the stop sign](previews/runner.gif) | [See the original MATLAB view](demo.gif)

## Run the crossing yourself

1. On GitHub, choose **Code > Download ZIP**. Extract the ZIP.
2. Open MATLAB. Set **Current Folder** to the folder that contains `run_demo.m`.
3. Paste the command below into the Command Window and press Enter.

```matlab
run_demo('pedestrian', '3d')
```

At 7.5 seconds the pedestrian starts walking. Watch the turning car and the car waiting on the south side. The whole simulation lasts 26.8 seconds. Run `run_demo` without arguments to pick a different case or switch to the overhead view.

The main simulation needs only MATLAB. The project ran in R2024a and R2026b. RoadRunner is optional.

## What the tests showed

On an ASUS V16 running Windows 11 and MATLAB R2026b, **34 of 34 traffic tests** and **33 of 33 unit tests** passed. The tests include drivers who break the rules, uncertain sensor readings, random arrivals and a check that the exported positions match the simulation.

| Scenario | Cars | Closest distance between cars | Collisions |
|---|---:|---:|---:|
| [Pedestrian crossing](roadrunner/pedestrian/replay_info.txt) | 3 | 1.02 m | 0 |
| [Queue](roadrunner/queue/replay_info.txt) | 12 | 1.23 m | 0 |
| [Stop sign violation](roadrunner/runner/replay_info.txt) | 4 | 1.70 m | 0 |

To repeat both checks, run these commands. The first prints a table. The second stops with an error if any unit test fails.

```matlab
run_all_tests
assertSuccess(runtests('AllWayStopTest'))
```

## Record the pedestrian crossing in RoadRunner

The 3D recording uses the same car and pedestrian positions as the MATLAB simulation. The camera follows the car turning right toward the south exit.

1. Use MATLAB, Automated Driving Toolbox, RoadRunner and RoadRunner Scenario R2026b.
2. Create a RoadRunner project with **Base + Add-ons and Scenarios**. Remember its folder and close RoadRunner.
3. In MATLAB, run `record_pedestrian` and select that project folder. If RoadRunner is installed elsewhere, pass its installation folder to `record_pedestrian` in parentheses and single quotes.
4. When MATLAB prints **Recording saved**, open the newest folder under `recordings`. The clip is called `PedestrianCrossing.mp4`. The full export and sample images are in `Originals`.

The clip covers 7.50 to 17.85 seconds of the original run. All three cars and the pedestrian are present throughout. To import the full run or another scenario, see [RoadRunner setup](ROADRUNNER_README.md).

## Explore the other cases

Replace `pedestrian` in the first command with any name below.

| Name | What it tests |
|---|---|
| `single` | stop, wait, then go |
| `fifo` | first to stop goes first |
| `tie_right` | simultaneous stop, car on the right goes first |
| `head_on_left` | head-on tie, left turn yields |
| `concurrent` | non-conflicting movements share the intersection |
| `deadlock4` | four simultaneous arrivals, patience timer breaks the tie |
| `queue` | three cars per approach |
| `pedestrian` | pedestrian enters the crosswalk mid-turn |
| `runner` | human driver runs the sign, other cars wait |
| `false_start` | noisy sensors, two cars start together and one backs off |
| `rush_hour` | random traffic |

## How the cars decide

Every 0.05 seconds, each car checks who has stopped, whose paths would cross and whether anyone is walking into its lane. Cars normally go in stop order. A tie goes to the car on the right, and a left turn waits for oncoming traffic. Cars can move together if their paths do not cross. When all four cars are waiting, a timer breaks the tie.

Set `P.v2x = true` to let cars share their exact stop times or `false` to estimate them from sensors. `P.sensorSigma` controls how uncertain those estimates are.

| Try this | MATLAB command |
|---|---|
| Compare waiting times as traffic gets heavier | `run_montecarlo` |
| Train a model to predict waiting time | `demo_nn_surrogate` |
| Export the roads and movements for all 11 scenarios | `aws_export_roadrunner('all')` |

## What happens when traffic builds up

I ran the same random traffic three ways. In one, the cars share their exact stop times (V2X). In the other two, they guess from sensors that are a little off or very off.

![Average delay and false starts as traffic gets heavier](previews/delay-results.png)

All 48 runs finished with no collisions and no gridlock. Cars that shared their stop times never had a false start. Cars using sensors had five. In the heaviest traffic, sharing stop times cut the average delay from 26.4 s to 23.7 s compared with the worst sensors. At medium traffic the sensor cars were slightly quicker.

## Predicting the delay

A small neural network learns the average delay from 120 simulated runs. It was then tested on 30 runs it had not seen.

![Training, accuracy and predicted delay](previews/neural-network-results.png)

It was off by about 1.6 s on the new runs (R² of 0.94). One prediction takes about 10 microseconds, compared with 0.48 s for a full simulation.

[See the full MATLAB output](previews/matlab-output.png)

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

Approaches 0, 1, 2 and 3 mean south, east, north and west. Use `L`, `S` or `R` to turn left, go straight or turn right.
