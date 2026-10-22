# Navigating

Nav2 was run end to end for the first time on 11 September 2026, on the arena
world with hardware rendering at a real time factor near 0.95. Before that it
had only been written, and `nav.launch.py` could not run at all because no map
existed. The numbers here are the baseline to compare a later failure against.

**The global planner is A\***: `nav2_smac_planner::SmacPlanner2D`, cost-aware.
It previously ran `NavfnPlanner` with `use_astar: false`, which is Dijkstra, so
the stack was not doing A\* at all. The old block is kept commented under its
replacement in `nav2_params.yaml`.

**Wait for the robot to settle before sending anything.** CHAMP needs about ten
seconds after the controllers activate. Driving before it has settled puts the
robot on its back, and every symptom after that points somewhere other than the
cause.

```bash
ros2 control list_controllers    # both "active" first
ros2 topic echo /odom/ground_truth --once --field pose.pose.position
#   z ~0.24 standing,  z ~0.10 on its back
```

Then send a goal. Prefer this over the RViz click while debugging: it prints the
result and the error code instead of leaving you to guess.

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 3.0, y: 0.0, z: 0.0}, \
   orientation: {w: 1.0}}}}" --feedback
```

Goals worth trying in the arena, all with at least 0.7 m of clearance:

| Target | What it exercises |
|---|---|
| `(3.0, 0.0)` | a straight line, the easy case |
| `(-1.0, 3.5)` | the opening into the north-west room |
| `(-5.0, 4.0)` | **going around `wall_inner_3`**, the real A\* test |
| `(0.0, -3.5)` | a crossing to the south |

## Watching it work

```bash
rviz2 -d /opt/ros/jazzy/share/nav2_bringup/rviz/nav2_default_view.rviz \
      --ros-args -p use_sim_time:=true
```

Fixed Frame `map`, then add these displays:

| Display | Topic | Shows |
|---|---|---|
| Map | `/map` | the SLAM map, growing live |
| Map | `/global_costmap/costmap` | the *inflated* map, what the planner may use |
| LaserScan | `/scan` | live lidar hits, the flattened 2D scan |
| Path | `/plan` | the A\* route |
| TF | | `map` -> `odom` -> `base_footprint` |
| PointCloud2 | `/velodyne_points/points` | the raw 3D lidar cloud, 8.6 Hz |
| MarkerArray | `/trajectories` | MPPI's candidate trajectories, 5 Hz |
| MarkerArray | `/slam_toolbox/graph_visualization` | the SLAM pose graph, 0.5 Hz |

Showing `/map` and `/global_costmap/costmap` together is the single most useful
view: it is the difference between what the robot knows and where the planner
will let it go.

The last two rows make the theory visible. `/trajectories` is the bundle of
candidate paths MPPI samples and scores every cycle, which is why the robot
sometimes commits to a curve that looks wrong at first. The pose graph is the
structure described under ["How slam_toolbox actually builds
it"](mapping.md#how-slam_toolbox-actually-builds-it): watch it snap into a new
shape when a loop closure fires. Both are silent unless something is running,
which is normal and not a symptom.

Both costmaps take the 3D cloud as well as `/scan`, so a PointCloud2 display on
`/velodyne_points/points` shows everything the planner can mark, from 0.20 m up.
The local costmap is a flat obstacle layer, not a voxel layer, and publishes no
voxel grid; [Obstacles that appear during a
mission](#obstacles-that-appear-during-a-mission) says why.

## Autonomous exploration

`go2_self_exploration` explores on its own: it looks for frontiers, the free
cells next to unknown ones in that robot's map, and sends the most useful one to
its Nav2 stack as a goal, again every second, until none is left. Each robot
gets its own SLAM map, Nav2 stack, frontier explorer, and mission controller;
the maps are not merged. The world, Gazebo clock bridge, and rosbridge are
shared. The default launch starts two robots, and `num_robots` controls the
count:

```bash
ros2 launch go2_bringup exploration.launch.py num_robots:=2
```

The world is random by default (R.C.3): every launch generates a fresh one, and
keeps each robot's spawn point clear. Its seed is in the header of
`/home/ws/worlds_generated/generated.sdf`; `seed:=` rebuilds that world, and
`world:=` explores a fixed file instead, the arena for example:

```bash
ros2 launch go2_bringup exploration.launch.py seed:=892135787
ros2 launch go2_bringup exploration.launch.py \
  world:=$(ros2 pkg prefix --share go2_sim_world)/worlds/arena.sdf
```

To keep the full terminal output and per-node ROS logs in the workspace instead
of losing them in the scrolling terminal, run the logging wrapper from `/home/ws`:

```bash
bash run_exploration.sh num_robots:=2 rviz:=false
```

It prints a unique directory under `/home/ws/logs/`; `console.log` contains all
launch and child-process output, while `ros/` contains ROS logger files. The
directory is on the mounted workspace, so it remains available after the
container restarts. To find the second robot's Nav2 startup messages, search
the printed directory:

```bash
grep -n -E 'go2_2.controller_server|go2_2.lifecycle_manager_navigation' \
  /home/ws/logs/exploration_*/console.log
```

`exploration.launch.py` spawns every robot at once and starts each robot's
SLAM/Nav2 stack 15 seconds after its spawn. On a machine that cannot bring
them all up together, spread the spawns out with `startup_stagger_sec` (seconds
between consecutive robots); `nav_startup_delay_sec` moves the Nav2 delay. A
headless, lower-load launch is:

```bash
ros2 launch go2_bringup exploration.launch.py num_robots:=2 gui:=false rviz:=false
```

The RGB camera is disabled by default in this launch to leave more Gazebo
resources for the robots' controllers and lidar processing; autonomous
exploration only uses the Velodyne. To include the RGB camera, pass
`disable_camera:=false`.

Wait until each robot's Nav2 servers are `active [3]` before starting its
mission; for example, check `/go2_2/controller_server` with
`ros2 lifecycle get /go2_2/controller_server`. Start and stop missions
separately.
The IDs and namespaces are `go2_1`, `go2_2`, etc.; each robot has its own
services and state topic:

```bash
ros2 service call /go2_1/start_mission go2_msgs/srv/StartMission
ros2 service call /go2_2/start_mission go2_msgs/srv/StartMission
ros2 topic echo /go2_1/robot_state
ros2 topic echo /go2_2/robot_state
ros2 service call /go2_1/stop_mission go2_msgs/srv/StopMission
```

Each SLAM instance publishes its map under its namespace (`/go2_1/map`,
`/go2_2/map`), in its own frame (`go2_1/map`, `go2_2/map`). That frame is
placed in the shared `map` frame at the robot's spawn pose, so RViz shows the
robots and their maps where Gazebo has them. See
[Running more than one robot](multi-robot.md). A relative `map_name` in `slam_toolbox.yaml` is important here:
slam_toolbox defaults to the absolute `/map`, which would make Nav2's
namespaced costmaps wait forever for their own map.

The web dashboard can start or stop each robot independently as well. When no
reachable frontier remains, that robot's explorer publishes `IDLE` and exits,
and its `node_controller` reports the mission as finished. RViz displays
`go2_1` by default; the shared TF tree contains every robot. For a headless run,
use `gui:=false rviz:=false`.

To watch the map grow and the goals it picks:

```bash
rviz2 -d /opt/ros/jazzy/share/nav2_bringup/rviz/nav2_default_view.rviz \
  --ros-args -p use_sim_time:=true \
  -r /map:=/go2_1/map \
  -r /scan:=/go2_1/scan \
  -r /plan:=/go2_1/plan \
  -r /global_costmap/costmap:=/go2_1/global_costmap/costmap \
  -r /local_costmap/costmap:=/go2_1/local_costmap/costmap \
  -r /velodyne_points/points:=/go2_1/velodyne_points/points
```

Set RViz's Fixed Frame to `map`. The command remaps the default view's map, scan,
and costmap subscriptions to `go2_1`; add a Map display on `/go2_2/map` and its
costmaps to see the other robot, in its place next to the first.

### Dropping obstacles in front of exploring robots

`obstacle_drop` adds obstacles while the robots explore, the way R.F.18 adds
them from the dashboard, without steering the robots itself. Every `--every`
seconds it picks the next robot that is walking, drops a box `--lead` metres in
front of it, and reports how close that robot came, how long it stood still,
whether the collision monitor stopped it, and whether it fell:

```bash
ros2 run go2_nav obstacle_drop --world /home/ws/worlds_generated/generated.sdf \
  --robots go2_1 go2_2 --every 40 --count 6 --csv drops.csv
```

Start it once the missions are running. It keeps boxes off the world's walls,
off the robots and off each other, and leaves them in place unless you pass
`--remove`. Results are under [Obstacles that appear during a
mission](#obstacles-that-appear-during-a-mission).

## Checking it is healthy

Run these in order. The first one that is wrong tells you where to stop looking,
because everything downstream of a broken stage lies.

```bash
ros2 topic echo /odom/ground_truth --once --field pose.pose.position  # 1. upright?
ros2 topic hz /clock                      # 2. ~950 Hz, 1 ms steps
ros2 control list_controllers             # 2. both active
ros2 topic hz /scan                       # 3. ~10 Hz
ros2 topic echo /scan --once --full-length | head -3   # 3. not all .inf
ros2 run tf2_ros tf2_echo map base_footprint           # 4. give it 2-3 s

# 5. every server must be "active".
#    map_server and amcl only exist on the nav.launch.py path; under
#    slam.launch.py they are absent and the call would hang forever waiting
#    for a service that will never appear, hence the timeout.
for n in map_server amcl planner_server controller_server bt_navigator \
         behavior_server velocity_smoother collision_monitor; do
  printf "%-20s " $n
  s=$(timeout 5 ros2 service call /$n/get_state lifecycle_msgs/srv/GetState \
        2>/dev/null | grep -o "label=.[a-z]*." | tail -1)
  echo "${s:-absent}"
done

# 6. the velocity chain, WHILE a goal is running.
#    ros2 topic hz takes one topic at a time, so measure them in parallel:
#    done in sequence, the goal finishes before the last one is sampled and
#    you get a false "no messages".
for t in /plan /cmd_vel_nav /cmd_vel_smoothed /cmd_vel; do
  ( r=$(timeout 8 ros2 topic hz $t 2>&1 | grep -m1 "average rate" \
        || echo "SILENT")
    printf "%-20s %s\n" "$t" "$r" ) &
done
wait
ros2 topic echo /cmd_vel --once           # non-zero while moving
ros2 topic echo /plan --once | head -5    # /plan is only 1 Hz, see below
```

Expected rates:

| Topic | Rate | Meaning |
|---|---|---|
| `/scan` | ~10 Hz, ~98% of bins finite | the converter feeds SLAM and the costmaps |
| `/plan` | 1 Hz | `planner_server` is producing a path |
| `/cmd_vel_nav` | 10 Hz | `controller_server`, matches `controller_frequency` |
| `/cmd_vel_smoothed` | 20 Hz | `velocity_smoother` |
| `/cmd_vel` | 20 Hz, non-zero while moving | `collision_monitor`, what CHAMP consumes |

Two traps in that table.

A fresh `tf2_echo` prints "unconnected trees" for a couple of seconds while its
buffer fills. That is not a fault, it is a cold TF listener.

`/plan` at 1 Hz is too slow for an eight second `hz` window to be reliable; it
reports `SILENT` often enough to mislead you. Confirm it with
`ros2 topic echo /plan --once` instead, which either prints a path or does not.

And the whole chain is silent unless a goal is active: with nothing running,
`/cmd_vel_smoothed` and `/cmd_vel` publish nothing at all, which is correct, not
a symptom. During a goal they run at 20 Hz *whether or not the robot is actually
moving*, because the smoother publishes zeros too. So the rate alone tells you
nothing either way. 20 Hz of zeros during an active goal is the signature of
"Nav2 thinks it is driving and the robot is not", which is a different bug from
silence.

## When a goal fails

The action result gives you a number and nothing else:

| Code | Name | What it really means |
|---|---|---|
| `205` | `START_OCCUPIED` | the robot's own cell is lethal or inscribed, often a costmap just cleared by a recovery and not yet repopulated |
| `206` | `GOAL_OCCUPIED` | your goal is within 0.35 m of an obstacle |
| `208` | `NO_VALID_PATH` | no route, typically speckle in the map |

```bash
ros2 interface show nav2_msgs/action/ComputePathToPose    # the full list
```

**The comparison that settles it.** Read `/map` and `/global_costmap/costmap` at
the same cell, in RViz or from a script:

- map `0` (free) but costmap `99`: that is inflation, so there is an
  occupied cell within 0.35 m. Hunt for speckle, not for a planner bug.
- map `0` but costmap `-1` (unknown) — a recovery just cleared the costmap and
  the static layer has not caught up. Wait two seconds.

## What was measured

- `slam.launch.py`, four goals in sequence: all reached, final position error
  against ground truth 0.12 m to 0.22 m, body tilt peaking at 8.8 degrees, no
  falls.
- `nav.launch.py`, three goals: all reached, but error against ground truth grows
  to 0.40 m to 0.74 m. Nav2 believes it is inside its own 0.25 m tolerance in the
  map frame, so roughly 0.3 to 0.5 m of that is AMCL localisation error. Worth
  remembering for R.F.6, which allows 1 m on the physical robot.
- Not yet 100% over long runs. A ten-goal tour aimed deliberately at corners and
  near-wall positions reached seven. Goals in open floor are reliable; goals
  tucked into corners are not. That is why exploration should pick frontier
  centroids in open space, not points hard against a wall.

## Obstacles that appear during a mission

R.F.18 adds obstacles while a robot is navigating: from the dashboard in
simulation, or a box put down in the lab. Nothing in the mission layer hears
about it. The robot finds out the way it finds out about anything, through its
lidar:

```
/scan, 0.30 to 0.75 m, and the Velodyne cloud, 0.20 to 0.75 m, feed all three:
  local costmap, 5 Hz   ->  MPPI, 10 Hz      bends the trajectory away
  global costmap, 1 Hz  ->  planner, 1 Hz    routes the path round
  collision monitor                          the last resort, slows or stops
```

The mission state stays `EXPLORING`. If the obstacle makes the goal
unreachable, Nav2 fails the goal and the explorer sets that frontier aside, as
it would for any other failed goal.

Three settings make the robot swing round an obstacle instead of stopping in
front of it and then turning. Each is explained where it is set in
`nav2_params.yaml`, and summarised under [Settings that navigation depends
on](#settings-that-navigation-depends-on-and-why):

- **`inflation_radius: 1.0` in both costmaps**, up from 0.55, so MPPI has a
  cost gradient to steer by from about a metre out.
- **The 3D cloud from 0.20 m in both costmaps**, as well as `/scan`, so an
  obstacle below the scan's 0.30 m band is seen by the planner and not only by
  the collision monitor. Out to 3 m in the local costmap, but only 1.5 m in the
  global one, which keeps marks for good and otherwise fills with false ones on
  a long exploration.
- **A flat obstacle layer in the local costmap**, where there used to be a voxel
  layer, because only a flat layer clears the floor that a trotting body tilts
  into the cloud's band.

MPPI's critics and sampling are unchanged; only its speed limits were raised,
for speed rather than for avoidance. Two avoidance changes were tried and
reverted.
The robot sometimes slows for about a second just after a box appears, with
going left and going right equally good, and sets off once it has picked a
side. A 2 Hz global costmap, to reroute the path sooner, did not shorten those
stops. Halving MPPI's `temperature` to 0.15, so the best samples count for more
and it picks a side sooner, did not shorten them either, and the robot fell on
the third trial.

### Measuring it

`obstacle_trial` drives the robot from the spawn to `(5, 0)`, across the open
middle of the arena. Once the robot has covered a metre, it spawns a box in
front of it, then scores the dodge against Gazebo's ground truth. Afterwards it
removes the box and drives back, which is the control leg with no obstacle, and
also shows that the costmaps clear where the box stood.

```bash
ros2 launch go2_bringup nav.launch.py map:=src/go2_nav/maps/arena.yaml rviz:=false
# a second terminal, once Nav2 is active
ros2 run go2_nav obstacle_trial \
  --world $(ros2 pkg prefix --share go2_sim_world)/worlds/arena.sdf \
  --lead 1.0 1.5 2.0 --offset 0.0 0.15 --repeat 2 --csv trials.csv
```

Use `nav.launch.py` for a series, not `slam.launch.py`. Its map is fixed, while
SLAM keeps each box in its map after it is removed, so the next trial would
start with the robot already avoiding it. `--lead` is the distance from the
robot's centre to the box's near face when the box appears. `--height 0.25`
drops a box below the scan's band, `--shape cylinder` a pole, and `--help` lists
the rest. A trial is invalid, not failed, when the robot is still turning out of
its last leg, or the box would land against a wall.

A trial passes when the robot does all of these:

| Check | Bar |
|---|---|
| Goal | reached, robot upright, no Nav2 recovery |
| Stopping | never stands still for more than 1.0 s between the box appearing and passing it |
| Collision monitor | never stops the robot |
| Clearance | robot centre at least 0.45 m from the box's surface, its 0.35 m radius plus 0.10 m |
| Reaction | already 0.10 m to one side while still at least 0.6 m from the box |

The bar was fixed before any tuning, and none of it moved afterwards.

### What was measured

Measured on 21 and 22 October 2026, in simulation, headless on a GPU. Twelve
trials per run, every lead and offset above twice, with a 0.5 m by 1 m box:

| Configuration | Passed | Closest pass | Median clearance | Longest stop | Control leg |
|---|---|---|---|---|---|
| Before, inflation 0.55 m | 7 of 9 valid | 0.54 m | 0.59 m | 1.7 s | 44.5 s |
| Local inflation 1.0 m | 11 of 12 | 0.44 m | 0.56 m | 0.8 s | 44.8 s |
| Both inflations 1.0 m | 11 of 12 | 0.46 m | 0.89 m | 0.9 s | 46.2 s |
| Final, first run | 12 of 12 valid | 0.70 m | 0.88 m | 1.0 s | 47.7 s |
| Final, second run | 9 of 11 valid | 0.53 m | 0.90 m | 1.5 s | 45.5 s |
| Final, at 0.25 m/s and 0.45 rad/s | 11 of 12 | 0.49 m | 0.89 m | 1.3 s | 41.4 s |

"Final" is the cloud in both costmaps as well as both inflations at 1.0 m. The
last row is the speed now configured; see [velocity
limits](#settings-that-navigation-depends-on-and-why). The control leg is the
median time back to the start with no obstacle, the price of the wider berth.

Every failure since the inflation change is one of three things. A stop just
over the 1.0 s bar, about one trial in twenty: the robot slows while it picks a
side, then goes round wide. A planner hiccup, "no valid path", that a costmap
clear fixes at once, twice in about 70 trials. And once, in 16 launches, a robot
that stood still on its very first goal for 90 s before walking off, three
recoveries counted against a trial whose box had not yet appeared. The first
run's one invalid trial, a box that would have landed against a wall, was run
again and passed. Before the change, every long stop was with the box 1 m away.
The collision monitor never stopped the robot on these boxes.

A 0.25 m box, which the scan cannot see, three trials each at a 1.5 m lead:

| Configuration | Passed | What happened |
|---|---|---|
| Scan only, the old local costmap | 0 of 3 | walked into it, centre within 0.15 to 0.19 m of its face, held off only by the collision monitor |
| Cloud in a local voxel layer | 0 of 3 | 155 to 260 phantom lethal cells on open floor, stalls of 2 to 5 s, two recoveries |
| Cloud in a local obstacle layer only | 1 of 3 | floor clean, but the path still ran through the box and MPPI stalled for up to 3 s |
| Cloud in both costmaps, out to 3 m | 3 of 3 | passed at 0.90 to 0.95 m, longest stop 0.7 s |
| Final: cloud out to 3 m locally, 1.5 m globally | 2 of 3 | passed at 0.56 to 0.91 m; the third stopped 1.5 s first |

A pole 0.5 m across and 1 m tall, six trials at a 1.5 m lead, with the final
configuration: 4 passed. Both failures were at the bar rather than near a
collision. One passed 0.447 m from the pole's surface, its side still about
0.29 m clear, and the other stood still for just over a second. Clearance
ranged from 0.45 to 1.07 m.

On the return legs, not one lethal cell appeared within 0.6 m of where a box
had stood, so a removed obstacle does not linger in the costmaps.

On `slam.launch.py`, the mission configuration, one trial per fresh launch: 1
of 3 passed. Both failures were stops of 1.3 and 1.4 s, with the robot still
passing 0.94 and 1.03 m out.

With two robots, under `exploration.launch.py`'s namespaces, `go2_1` was sent
by a Nav2 goal straight through the spot where `go2_2` stood, and went round it
1.42 m away, centre to centre. In 160 s explorations they came no closer than
1.17 m with the new parameters, and 0.87 m with the old. In some runs `go2_1` fell within seconds of its first exploration
goal: 1 of 2 runs with the old parameters, 3 of 5 with the new ones, so the
change neither causes nor cures it. Those runs started exploring as soon as
Nav2 was active, without the settling time CHAMP needs after its controllers
start, which is the likely cause; the single-robot trials waited, and never
fell at the start.

**Exploring a random world while obstacles are dropped in front of the robots.**
Two robots explored the same random world, seed 592031716, for 330 s, while
`obstacle_drop` put a box 1.5 m ahead of one of them every 40 s, up to six:

| Configuration | Frontiers reached, both robots | Boxes | Closest pass | Falls |
|---|---|---|---|---|
| Original parameters | 9 of 12 | 6 | 0.58 m | 0 |
| Cloud out to 3 m in the global costmap | 6 of 27 | 4 | 0.56 m | 0 |
| Final, out to 1.5 m | 9 of 16 | 6 | 0.59 m | 0 |

Every box was walked round, and the collision monitor never had to stop a robot.
With the cloud out to 3 m, marks of floor and of the other robot piled up in
the global costmap until neither robot could plan a path to most of its
frontiers. In every configuration some goals fail because a box now sits on or
beside them; the explorer sets those aside for 30 s and tries elsewhere.

Not measured: the physical robot. The Go2 X carries no Velodyne, and R.M.1 and
R.M.3 rule out adding one. Both costmaps' `velodyne` source has to be pointed at
the cloud it does publish, and the 0.20 m band checked against its own floor
returns, before the numbers above mean anything there.

## Settings that navigation depends on, and why

Six values are set the way they are for reasons that are not obvious from the
value alone. Changing any of them back will break navigation in a way that does
not point at the setting.

**`yaw_goal_tolerance: 3.15`**, in `general_goal_checker`. Anything at or above
pi accepts any final heading, which is what R.F.6 asks for. At
the Nav2 default of 0.25 rad the robot reaches a goal to within 0.15 m, cannot
settle the last few degrees of heading, and turns on the spot until the action
times out, then stays wedged for every goal sent afterwards.

**`set_initial_pose: true`** with `initial_pose` at the origin, in `amcl`.
Without it `nav.launch.py` cannot finish starting. AMCL will not publish
`map`->`odom` until it has a pose, the global costmap runs in the map frame and
blocks activating while that transform is missing, and the lifecycle manager
gives `planner_server` 60 s before aborting the whole bringup. Setting the pose
from RViz afterwards does not help, because bringup has already failed.

**`min_height: 0.30`** in `pointcloud_to_laserscan.yaml`. Standing still the
transform is excellent, 0.16 degrees of real body tilt against 0.22 in TF.
Trotting, the body reaches 7 degrees at about 4 Hz, and the transform used to
project the cloud carries a 0.045 s offset, so it is out of phase with the real
attitude. Ground returns then land above z=0. Because the converter keeps the
*minimum* range in each output bin, one leaked ground point at 2 m overwrites
the real wall at 5 m, and the SLAM map fills with isolated occupied cells on
open floor. Nav2 inflates each one into a 0.35 m disc of untraversable cost,
which is how you end up with the planner reporting no valid path from the middle
of an empty room.

**Velocity limits below the gait ceiling.** MPPI and the velocity smoother allow
0.25 m/s forward, 0.04 m/s sideways and 0.45 rad/s of turn, against the 0.3,
0.25 and 0.5 that `gait.yaml` allows, with accelerations halved. They were 0.2
and 0.35 until 22 October 2026. The raise was measured over 24 obstacle trials
each: no falls either way, the 99th-percentile body tilt went from 6.0 to 6.8
degrees, and an obstacle-free leg got 10% quicker, mostly from turning faster,
since MPPI rarely uses the forward ceiling. Driving at the ceiling, especially
with strafe and yaw applied together, puts the robot on its back. That is worth knowing not because
falling is dramatic but because of what it does to the diagnosis: a robot on its
back points the Velodyne at the sky, so `/scan` goes to nonsense and every
downstream symptom points somewhere other than the cause.

**`inflation_radius: 1.0` in both costmaps.** MPPI steers away from an obstacle
by the slope of the cost around it, and at the old 0.55 m that slope was 0.20 m
wide: past the robot's 0.35 m radius, the cost fell from about 138 to nothing.
A box dropped 1 m ahead gave no signal until a sampled trajectory was nearly on
it, and the robot stood still for up to 1.7 s before turning. The two costmaps
have to match. With the global one left at 0.55, the replanned path skirted the
obstacle at 0.55 m while MPPI pushed further out, and the robot passed as close
as 0.44 m.

**The cloud, from 0.20 m, in a flat obstacle layer.** The scan's band starts at
0.30 m, so a lower box is invisible to it; the robot walked into a 0.25 m one,
held off only by the collision monitor. Both costmaps therefore also read the
cloud, from 0.20 m like the collision monitor. Two things break it. In a voxel
layer, floor that the trotting body tilts into the band is marked and never
cleared, because floor returns lie below the band and clear nothing, so the
local costmap fills with phantom obstacles. And in the local costmap alone, the
global path still runs straight through the low box and MPPI stalls against it
for seconds. Its reach is 3 m in the local costmap but 1.5 m in the global
one. The global costmap keeps every mark until a later ray crosses it, and at
3 m it filled up, over a long exploration, with leaked floor and with the other
robot's old positions, until neither robot could reach its frontiers.
