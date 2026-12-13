# Play a full scenario in RoadRunner

MATLAB decides when each car can move. RoadRunner shows those movements in 3D. The saved files under `roadrunner/` let you see the inputs for each case.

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

**Automatic import** requires Automated Driving Toolbox. Create a RoadRunner project with the scenario assets, then select it below. The Windows example uses R2026b. Adjust the installation folder for your system.

```matlab
project = uigetdir(pwd, 'Select the RoadRunner project');
assert(ischar(project), 'Select a project to continue.');
install = 'C:\Program Files\RoadRunner\R2026b\roadrunner';
rr = import_aws_roadrunner(project, install, 'queue');
rr = import_aws_roadrunner(rr, '', 'pedestrian', 0, project);
rr = import_aws_roadrunner(rr, '', 'runner', 0, project);
```

Play each saved scene with its matching scenario. Frame the intersection in a fixed view to keep off-stage parking outside the shot. Use 46 s for queue, 27 s for pedestrian and 26 s for runner.

RoadRunner can substitute a sedan for the pedestrian. If the asset check fails, select Ped01, assign Characters > Citizen_Male in Attributes, and save. Check the south crossing around 11.5 s.

The [RoadRunner recording](previews/PedestrianCrossing.mp4) was made on the ASUS V16 using three sedans and one Citizen_Male character. Each follows 208 saved positions, one every 0.05 seconds. For a short camera-follow recording, run `record_pedestrian` from the project folder.

**Manual import:** in Scene Editing, File > Import > OpenDRIVE `intersection.xodr` (keep the original coordinates). In Scenario Editing, import each CSV as CSV Trajectory. For `ped01.csv`, change the actor's asset to a pedestrian (Citizen_Male).

`roadrunner/make_intersection_xodr.py` regenerates the road and checks the centre of each car path against the driving lanes (Python 3, standard library only).
