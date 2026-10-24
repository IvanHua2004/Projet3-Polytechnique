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
its Nav2 stack as a goal, again every second, until none is left. It only
aims at frontiers the robot can reach through known free space, at a spot
0.35 m or more from obstacles, and sets each goal aside for 30 s once Nav2
reports it reached or failed. Each robot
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

`start_mission` and `stop_mission` come from `node_controller`, which starts
with the web bridge (`web_bridge:=true`, the default). Without it, call the
mission manager directly: `/go2_1/mission_manager/start` with
`"{robot_id: go2_1}"`.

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

`obstacle_drop` drops obstacles in front of exploring robots, as R.F.18 does
from the dashboard, and reports for each one the closest pass, the longest
stop, collision-monitor time and falls. Start it once the missions run:

```bash
ros2 run go2_nav obstacle_drop --world /home/ws/worlds_generated/generated.sdf \
  --robots go2_1 go2_2 --every 40 --count 6
```

It drops only where the world generator could place an obstacle: against a
wall at most, 1.2 m from other obstacles, 0.9 m from robots, never sealing a
passage. A test checks that the generator's own obstacles pass the same rules.
Flags are in the [README](../README.md#flags), results
[below](#obstacles-that-appear-during-a-mission).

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

R.F.18 adds obstacles mid-mission, from the dashboard or by hand in the lab. The
mission layer is not told; the robot sees them through its lidar:

```
/scan, 0.30 to 0.75 m, and the Velodyne cloud, 0.20 to 0.75 m, feed all three:
  local costmap, 5 Hz   ->  MPPI, 10 Hz      bends the trajectory away
  global costmap, 1 Hz  ->  planner, 1 Hz    routes the path round
  collision monitor                          last resort, slows or stops
```

The mission stays `EXPLORING`. If the obstacle blocks the goal, Nav2 fails it
and the explorer sets that frontier aside.

Three settings in `nav2_params.yaml` make the robot swing round an obstacle
instead of stopping and then turning ([why](#settings-that-navigation-depends-on-and-why)):

- **`inflation_radius: 1.0`** in both costmaps, was 0.55: MPPI gets a cost
  slope to steer by from about 1 m out.
- **The Velodyne cloud from 0.20 m** in both costmaps, besides `/scan`, so
  obstacles under the scan's 0.30 m band are planned around. Its range is 3 m
  locally, 1.5 m globally.
- **A flat obstacle layer** in the local costmap, instead of a voxel layer.

MPPI's critics are unchanged. A 2 Hz global costmap and `temperature: 0.15`
were tried and reverted: neither shortened the pause of about 1 s while the
robot picks a side, and the second made it fall once.

### Measuring it

`obstacle_trial` drives the robot, drops an obstacle in its path, and scores
the dodge against Gazebo's ground truth. Each trial then drives back with no
obstacle, as a control. Use `nav.launch.py`; SLAM would keep each removed box
in its map.

```bash
ros2 launch go2_bringup nav.launch.py map:=src/go2_nav/maps/arena.yaml rviz:=false
A=$(ros2 pkg prefix --share go2_sim_world)/worlds/arena.sdf
ros2 run go2_nav obstacle_trial --world $A --lead 1.0 1.5 2.0 --offset 0.0 0.15 --repeat 2
ros2 run go2_nav obstacle_trial --world $A --random --repeat 10 --lead 1.0 2.0 \
  --offset -0.3 0.3 --shape box cylinder
ros2 run go2_nav obstacle_trial --world $A --random-route --repeat 4
```

Lists run as every combination; `--random` draws within their ranges, and
`--seed` replays a run. `--height 0.25` tests a box below the scan. All flags
are in the [README](../README.md#flags). A trial is invalid, not failed, when
the robot is still turning from its last leg or the drop spot breaks the
placement rules.

A trial passes when the robot does all of these (fixed before tuning):

| Check | Bar |
|---|---|
| Goal | reached, upright, no Nav2 recovery |
| Stopping | never still for more than 1.0 s between drop and pass |
| Collision monitor | never stops the robot |
| Clearance | centre 0.45 m or more from the box, its 0.35 m radius plus 0.10 m |
| Reaction | 0.10 m to one side while still 0.6 m or more from the box |

### What was measured

21 and 22 October 2026, simulation. Twelve trials per run, every lead and
offset above twice, 0.5 m by 1 m box:

| Configuration | Passed | Closest pass | Median clearance | Longest stop | Control leg |
|---|---|---|---|---|---|
| Before, inflation 0.55 m | 7 of 9 valid | 0.54 m | 0.59 m | 1.7 s | 44.5 s |
| Local inflation 1.0 m | 11 of 12 | 0.44 m | 0.56 m | 0.8 s | 44.8 s |
| Both inflations 1.0 m | 11 of 12 | 0.46 m | 0.89 m | 0.9 s | 46.2 s |
| Final, first run | 12 of 12 valid | 0.70 m | 0.88 m | 1.0 s | 47.7 s |
| Final, second run | 9 of 11 valid | 0.53 m | 0.90 m | 1.5 s | 45.5 s |
| Final, at 0.25 m/s and 0.45 rad/s | 11 of 12 | 0.49 m | 0.89 m | 1.3 s | 41.4 s |
| Same, with the safety zone that points where the robot goes | 11 of 12 | 0.52 m | 0.88 m | 1.1 s | 42.7 s |

"Final" adds the cloud to both costmaps. The last row is the speed now set. The
control leg is the median time back with no obstacle. Failures since the
inflation change: a stop just over 1.0 s while picking a side (about 1 trial in
20), a "no valid path" fixed by the next costmap clear (2 in about 70), and one
robot idle for 90 s on its first goal (1 launch in 16). The collision monitor
never stopped the robot.

A 0.25 m box, below the scan, three trials at a 1.5 m lead:

| Configuration | Passed | What happened |
|---|---|---|
| Scan only, old local costmap | 0 of 3 | walked into it, held off only by the collision monitor |
| Cloud in a local voxel layer | 0 of 3 | 155 to 260 phantom cells on open floor, stalls of 2 to 5 s |
| Cloud in the local costmap only | 1 of 3 | the path still ran through the box; MPPI stalled up to 3 s |
| Cloud in both, out to 3 m | 3 of 3 | passed 0.90 to 0.95 m out |
| Final: 3 m locally, 1.5 m globally | 2 of 3 | passed 0.56 to 0.91 m out; the third stopped 1.5 s first |
| Same, with the new safety zone | 2 of 3 | passed 0.81 to 0.98 m out; the third stopped 1.7 s first |

Other results with the final configuration:

- **A pole** 0.5 m across: 4 of 6 passed, both failures at the bar (0.447 m
  clearance, a stop just over 1 s); 4 of 4 with the new safety zone.
- **Return legs**: no lethal cell within 0.6 m of a removed box.
- **`slam.launch.py`**: 1 of 3 passed; the others stopped 1.3 and 1.4 s but
  passed 0.94 and 1.03 m out.
- **Two robots**: `go2_1` sent through `go2_2`'s spot went round it 1.42 m away,
  centre to centre. Robots that start exploring before CHAMP settles can fall
  at their first goal, with old and new parameters alike.

Two robots exploring seed 592031716 for 330 s, a box 1.5 m ahead of one every
40 s:

| Configuration | Frontiers reached | Boxes | Closest pass | Falls |
|---|---|---|---|---|
| Original parameters | 9 of 12 | 6 | 0.58 m | 0 |
| Cloud out to 3 m globally | 6 of 27 | 4 | 0.56 m | 0 |
| Final, 1.5 m globally | 9 of 16 | 6 | 0.59 m | 0 |

At 3 m, false marks piled up in the global costmap until most frontiers were
unreachable.

Not measured: the physical robot. The Go2 X has no Velodyne, so both costmaps'
`velodyne` source must be pointed at the cloud it does publish, and the 0.20 m
band checked against its floor.

## Settings that navigation depends on, and why

Seven values are set the way they are for reasons that are not obvious from the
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
and 0.35 until 22 October 2026; over 24 obstacle trials each, the raise caused
no falls, took the 99th-percentile tilt from 6.0 to 6.8 degrees, and made an
obstacle-free leg 10% quicker. Driving at the ceiling, especially
with strafe and yaw applied together, puts the robot on its back. That is worth knowing not because
falling is dramatic but because of what it does to the diagnosis: a robot on its
back points the Velodyne at the sky, so `/scan` goes to nonsense and every
downstream symptom points somewhere other than the cause.

**`inflation_radius: 1.0` in both costmaps.** MPPI steers by the cost slope
around an obstacle. At 0.55 m that slope was 0.20 m wide, so a box 1 m ahead
gave no signal and the robot stood still up to 1.7 s before turning. Both
costmaps must match: with the global one at 0.55, the path hugged the box while
MPPI pushed out, and the robot passed 0.44 m away.

**The cloud, from 0.20 m, in a flat obstacle layer.** The scan starts at
0.30 m, and the robot walked into a 0.25 m box, so both costmaps also read the
cloud. A voxel layer never clears the floor the trotting body tilts into the
band, and fills with phantoms. With the cloud only in the local costmap, the
path still runs through the box and MPPI stalls. The range is 3 m locally but
1.5 m globally: the global costmap keeps marks until a ray crosses them, and at
3 m it filled with false ones over a long exploration.

**The collision monitor's zone points where the robot is going.** In
`approach` mode the monitor slows the robot before its zone reaches an
obstacle. Once an obstacle is inside the zone, though, it blocks every command,
turning and reversing too, and recoveries time out while the logs keep
scrolling. The costmaps keep the robot's centre only 0.35 m from walls, so any
part of the zone reaching further can trap it, as in the 1.05 m dead ends of
random worlds. The zone is now the Go2 plus 0.10 m ahead when driving forward,
behind when reversing, and a 0.30 m circle when turning on the spot: a wall
ahead stops forward motion, never turning or backing away. Seed 829588262,
23 October 2026:

| Safety zone | Two robots exploring 15 min | One robot in and out of a dead end |
|---|---|---|
| 0.90 by 0.52 m rectangle | both frozen for the last 7 and 10 min | stuck; 2 of 2 spins timed out |
| Rectangle, 0.40 m circle when turning | both stuck for 8 and 11 min, one fell | out in 58 s |
| Ahead or behind only, 0.30 m circle when turning | never frozen, no fall; walked 10 and 15 min | out in 51 s, no recovery |

The stops left in that run came from the explorer: it re-sent a frontier Nav2
reported reached at once, 307 times, and gave up after goals outside the walls.
With the explorer now aiming only at reachable spots and setting reached goals
aside, the same 15 minutes ended with `go2_1` done ("no reachable frontier
remains", 12 of 15 goals reached) and `go2_2` still exploring (13 of 16), with
no freeze and no fall.

More 15-minute runs with everything in place, 24 October 2026:

| World (seed) | `go2_1` | `go2_2` |
|---|---|---|
| 829588262 again | 15 of 16 goals, walking throughout | fell on its first goal, sent 4.5 s after its legs came up |
| 650592895 | 14 of 19, walking throughout | 8 of 26; gave up after goals it could not plan to from a dead end |
| 271100858 | done after 10 min, 9 of 15 | 13 of 16, walking throughout |

No robot froze. On seed 650592895, `compare_maps` against `map_world`'s
reference gave 99.0% of the floor for `go2_1` and 93.8% for `go2_2`, with 99.9%
of the walls found.

Start a mission only once that robot's `joint_group_effort_controller` has been
active for about 15 s: a robot spawns upright, so standing proves nothing, and
one sent off sooner can fall. Under load, a robot's Nav2 can also fail to come
up at all ("Aborting bringup" after a SLAM state change times out); relaunch.
