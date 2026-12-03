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

`go2_self_exploration` explores on its own: `frontier_explorer_node` looks for
frontiers — free cells next to unknown ones on `/map` — and sends the highest-utility
one to its Nav2 stack as a goal, re-evaluating every second until none is left.
It only aims at frontiers the robot can reach through known free space, at a
spot 0.35 m or more from obstacles, coordinates chosen goals with peers over
`/exploration_goals` (cliff blocks over `/exploration_drops`, the end of the
exploration over `/exploration_complete`), and sets each
goal aside for 30 s once Nav2 reports it reached or failed. Each robot gets its
own SLAM map (`/go2_N/map`), Nav2 stack, `frontier_explorer_node`,
`state_manager_node`, and `node_controller`, while `map_merger` (`go2_nav`)
fuses the per-robot SLAM maps onto the shared `/map`. The world, Gazebo clock
bridge, `map_merger`, `obstacle_bridge`, and rosbridge are shared. The default
launch starts two robots, and `num_robots` controls the count:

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
mission. The launch stack automatically monitors the initialization of all
controllers and Nav2 stacks, and displays `ALL SET: READY TO EXPLORE!` in the
terminal once every robot's setup is complete. Start and stop missions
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

The web dashboard can start or stop each robot independently as well. When the
exploration ends, that robot's `frontier_explorer_node` cancels any goal still
under way and publishes `ExplorationStatus::SUCCEEDED` on `exploration_status`,
and `state_manager_node` halts the robot and transitions it back to `IDLE` (or
to `RETURNING` if exploration ended with `FAILED`). It ends in three ways (R.F.4):

- **The map is explored.** Frontiers never quite run out: the inside of walls
  and obstacles stays unknown, seen through the lidar's gaps, and so do the
  shadows behind obstacles. Each second, the explorer splits the unknown cells
  of the merged `/map` into pockets and leaves aside those it could see no more
  of: a pocket seen only through gaps of 0.5 m or less, however many (a leak),
  or whose wider openings lie within 1 m of a goal this robot reached all but
  0.5 m at most (it stood there and still could not see in: a crate face the
  map drew free; a corridor it only reached the mouth of still counts),
  and an enclosed one under 0.5 m² (a shadow) or with less than a tenth of its
  border free (the inside of a wall or a crate). A pocket on the map's edge goes
  on past it and always counts, unless it is a leak: the inside of a wall that
  joins the outer walls reaches the edge too. With a safety zone, only its inside
  counts. Once five checks in a row find nothing else left, the robot stops and
  announces it on `/exploration_complete`, and every other exploring robot stops
  too, wherever it is. The log gives the share of the map known.
- **No goal is left for this robot**, ten searches in a row, one a second (a
  frontier another robot is heading to still counts, one set aside after a
  failed goal does not). The search goes on while a goal is under way, so a
  robot does not walk on to a frontier another robot has already seen. This
  only stops that robot: the rest of the map may still be open to the others.
- **Ten goals fail in a row**, or the robot cannot enter the safety zone:
  `FAILED`.

A goal Nav2 accepts after the exploration dropped it, a stop crossing it on the
way, is cancelled as soon as Nav2 answers. RViz displays `go2_1` by default; the shared TF tree contains
every robot and `/map` holds the merged fleet map. For a headless run, use
`gui:=false rviz:=false`.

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
ros2 run go2_sim_tools obstacle_drop --world /home/ws/worlds_generated/generated.sdf \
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
ros2 topic hz /clock                      # 2. ~250 Hz (clock_rate) at real time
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
| `/cmd_vel` | 20 Hz, non-zero while moving | `collision_monitor`, and anyone else driving the robot |
| `/cmd_vel_safe` | as `/cmd_vel` | `cliff_guard`, what CHAMP consumes: `/cmd_vel` with the translation taken out while it heads for a drop |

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
| `205` | `START_OCCUPIED` | the robot's centre is within 0.35 m of an obstacle, or a costmap was just cleared by a recovery and not yet repopulated. The escape recovery should have driven it out first (below) |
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

**The escape recovery.** The gait drifts, turning on the spot most of all, so a
robot can stop with its centre within `robot_radius` (0.35 m) of a wall. The
planner then refuses every goal with `205`, and Nav2's own BackUp, Spin and
DriveOnHeading refuse to move, because each first checks the footprint where
the robot stands. Frontier exploration then gave up after ten failed goals in
as many seconds, leaving the robot upright and still.

`go2_nav`'s tree (`behavior_trees/navigate_to_pose.xml`) answers `205` with
`go2_nav::Escape` (`src/escape.cpp`), then plans again. It reads both costmaps,
since the sensors see nothing nearer than 0.45 m and a wall that close may be
only in the map, and acts only when the robot's cell is inscribed in one of
them, the condition the planner and MPPI refuse. Its candidates are 0.1 m/s
forward or back, straight or turning, and a 0.04 m/s step to either side. It
drives the one that leaves the centre furthest from obstacles without bringing
its `footprint` (0.70 x 0.31 m) within 5 cm of one, until the centre is 0.45 m
clear or it has gone 0.3 m. A turn swings the body's ends, so beside a wall
the step aside is usually the only one allowed. The body is checked with
Nav2's `FootprintCollisionChecker`, every cell of its outline. The gait drifts
as it steps, back about half as far, so when the body comes too near it plans
again from there, and a way that has not moved the robot in 2 s gives way to
the next. It also leads the recoveries after a failed `FollowPath`, where it
steps aside at once unless the robot's cell is inscribed. In the
behavior_server log:

```
Escaping from 0.25 m of the nearest obstacle at 0.00 m/s ahead, -0.04 m/s left, 0.00 rad/s
Escaped, 0.45 m from the nearest obstacle
```

`No way out` means every way comes too near something, and `Escape held every
way` that none moved the robot. Its commands still pass through the smoother
and the collision monitor. The monitor holds a command once an obstacle is
inside its zone for that motion, but its sources share the 0.45 m minimum
range, so in simulation it does not see a wall beside the robot and does not
hold the step away from it.

**What the recoveries keep.** The sensors are blind near the robot: Gazebo's
Velodyne returns nothing within 0.5 m and sits 0.2 m ahead of the centre, and
the ground filter drops points within 0.45 m of it, so nothing is seen up to
0.7 m ahead and 0.45 m to the sides and behind. An obstacle marked before the
robot came that close cannot be marked again. The stock recoveries cleared
both costmaps entirely, then Spin and BackUp checked only the local costmap,
with the body as the 0.35 m circle of `robot_radius`. At the end of a corridor
that is how a robot swung its hind legs onto a fire extinguisher, a 16 cm
cylinder that fits between them, and trapped it there.

So the tree clears with `ClearCostmapExceptRegion` instead, keeping a square
with 2 m sides round the robot (`reset_distance` is the side, so at least 1 m
in every direction, the blind zone and the escape's reach), and the escape is
the only recovery left that moves the robot. Spin and the stock BackUp are
gone from it: the lidar sees all round, so turning showed it nothing new, and
the escape already backs away with the real body checked. Stale marks far from
the robot are still cleared, and ones inside the square are cleared by the
lidar's rays as soon as it can see them again.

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

## Stopping short of a drop

A downward step too deep to take stops the robot before it reaches the edge,
whatever is driving it: Nav2 exploring or following waypoints, a recovery, a
person on the keyboard. The detection comes from the depth camera alone, not
from the map or the world file.

```
d455/points --> cliff_guard --> cmd_vel_safe --> CHAMP
cmd_vel -------^      |------> cliff_edges --> both costmaps' cliff_layer
(from anyone)         |------> cliff_stop  --> frontier_explorer_node (/exploration_drops)
                      `------> safety_alert --> rosbridge --> dashboard
```

`cliff_guard` (`go2_nav`, started by `robot.launch.py` on every robot that has
its D455) is the only thing the gait listens to. It does three things.

It finds the edges. Each column of the camera's 160 x 120 cloud is walked up
from its lowest ray. A ray that passes over an edge lands far beyond and far
below the ground seen so far; when the gentlest ground that could join the two
is steeper than 17 degrees and falls more than 0.15 m, the ground is not there.
That is what tells a ledge from a hill: over a crest a ray also lands low, but
along a line a walkable slope explains. It also means a ledge is only called
one from about 1.3 m; further off it reads as a slope, and nothing is lost,
because the robot stops 0.9 m from it. A ray that returns nothing counts as a
drop too. The reasoning is in `include/go2_nav/cliff_detector.hpp`.

It stops the robot. A command whose direction of travel leads the robot's
centre to within 0.9 m of an edge has its translation taken out, for as long as
it keeps asking; the gait walks on the last command it was given, so a command
let through earlier is overridden too. Turning on the spot and walking away are
always let through. The camera looks ahead only, so edges are remembered while
the robot is within 3 m of them, and backing or stepping sideways into one is
stopped as well. With the camera silent for a second, no translation gets
through at all; after three, that is an alert too.

It says so. One `go2_msgs/SafetyAlert` on `safety_alert` as a stop begins,
which the dashboard shows with the robot, the cause and the time, and which the
backend logs ([api-contract.md](../../website/docs/api-contract.md#safety-alerts)).
The remembered edges go to `cliff_edges`, which each costmap marks in a
`cliff_layer` of its own (`go2_nav::CliffLayer`), so the planner routes round a
drop it has seen. An edge cliff_guard clears is cleared there too.

To see it, put a robot on `tunnels.sdf`'s gallery, 1.6 m up and 5.8 m from its
open edge at x = 68.8, and drive it at the edge:

```bash
ros2 launch go2_bringup exploration.launch.py num_robots:=1 \
  world:=$(ros2 pkg prefix --share go2_sim_world)/worlds/tunnels.sdf \
  world_init_x:=63.0 world_init_y:=0.0 world_init_z:=1.85
ros2 topic echo /go2_1/safety_alert &
ros2 topic pub -r 20 /go2_1/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.25}}"
```

Measured that way on 11 November 2026: with one forward command and then
silence, with the command repeated at 20 Hz for 20 s more, and with a Nav2 goal
on the floor beyond the edge, the robot stopped 0.96 to 1.07 m short of the
edge each time and stayed on the gallery; backing away at 0.1 m/s was let
through; one alert per approach.

What it does not do: a drop shallower than about 0.6 m that is already under
the camera's lowest ray when the robot starts, 0.7 m ahead of its centre, is
not seen until the robot has looked at it from further back. And
`disable_d455:=true` removes the guard with the camera: CHAMP then takes
`/cmd_vel` directly.

## Staying inside the safety zone (R.F.19)

The operator draws a rectangle on the dashboard's map, of at least 4 m² and
more than 1.4 m between opposite sides. It holds for the whole fleet: the
backend sends it to every robot, which navigates only inside it from then on.

```
dashboard --PUT /api/geofence--> backend --/{id}/set_geofence--> state_manager
                                                                   |  geofence (latched,
                                     +-----------------------------+  PolygonStamped, "map")
                                     v                             v
                      both costmaps' geofence_layer       frontier_explorer_node
```

`state_manager` (`go2_state_manager`, `GeofenceGuard` and `GeofencePolicy`) owns the zone. It
refuses a zone that is not a convex polygon, covers less than 4 m², leaves no
point 0.7 m from every side, or crosses `operating_area` (below). The zone may
be anywhere else, away from the robots and their bases. `validate_only` checks a zone
without applying it: the backend asks every robot first, and if one refuses,
none takes it, so no robot is left without a zone because another one could
not take it. An accepted zone is published on `geofence`, latched, in the
shared `map` frame. It also:

- refuses a trajectory waypoint where the robot's body would not fit inside
  the zone, and ends a running trajectory `BLOCKED` if the new zone leaves one
  of its remaining waypoints outside;
- sends a robot that is IDLE and not wholly inside the zone to its nearest
  point 0.7 m inside, as a one-waypoint trajectory: the robot shows `NAVIGATING`, "Entrée
  dans la zone de sécurité". Two robots walking in get points at least 1.2 m
  apart (`go2_nav::shared_entry_point`): each works the sharing out alike, from
  the robots' positions in TF, in the order of their names, which a reading a
  moment late cannot swap; a robot already inside is kept clear of, and one
  whose pose is over 5 s old is taken as gone. Positions change as robots
  walk, and a robot that set off earlier aimed from where it stood then, so
  each walking robot works its point out again every tick and walks to the new
  one once it has moved over 0.5 m: robots setting off 20 s apart once aimed
  0.2 m apart before that. It does so once per new zone: a robot stopped by the
  operator on the way stays where it is, and a mission started outside the
  zone leaves the way in to the explorer. The same zone sent again (the backend
  does so to a robot back online) changes nothing, and a low battery does not
  turn the walk in into a return home.

A return home overrides the zone: the robot drops it and goes straight to its
base, and while `RETURNING` it refuses a new zone but takes its removal. The
backend removes the zone for the whole fleet on a return to base.

Nav2 plans on the robot's own SLAM map, while the dashboard and the explorer
show the merged one. A zone or a waypoint that only the other robot has
mapped is off that map, and Nav2 fails such a goal at once ("outside
bounds"). The state manager and the explorer then send the robot first to the
free cell of its own map nearest the goal, at least `robot_radius` plus
0.15 m (0.5 m) from any wall (`go2_nav::step_on_own_map`, in
`go2_nav/robot_frames.hpp` with the other helpers both share), and aim again
once it is reached and SLAM has drawn
what the robot now sees. A step that gets the robot closer is no failure. In
the state manager, `nav_abort_limit` steps in a row that do not get it 1 m
closer block the trajectory; in the explorer,
10 entry goals in a row that do not get it 0.5 m closer fail the exploration.

`go2_nav::GeofenceLayer`, in both costmaps before the inflation layer, places
the zone in the costmap's own frame through TF (`go2_N/map`, `go2_N/odom`).
While the robot's whole body is inside, a band along the edge is lethal and the
rest of the outside inscribed: no path leaves the zone. While its centre is
outside, the outside costs 200 instead, so the robot is not boxed in lethal
cells and the planner takes the shortest way in. In between (centre in, body
across the line), the layer keeps what it had, and the escape recovery drives a
robot caught on the line inwards. The reasons for each setting are in
[nav2-settings.md](nav2-settings.md#local_costmaplocal_costmapgeofence_layer).

`frontier_explorer_node` reads the same topic. It keeps only the frontiers
with cells inside the zone, reached without leaving it, aims at the part
inside, and places each goal where the robot's body fits 0.1 m clear of the
line. A robot outside the zone is sent in first, to the same point as the state
manager would choose; that goal is not announced to the other robots, and after
10 tries that leave the robot outside, the exploration fails. Any goal whose
path has not shortened by 0.5 m in 90 s is given up as a failure: Nav2 once
kept a robot 17 minutes on a goal it could not reach. A new
zone that leaves the current goal outside cancels it, without banning it or
counting it as a failure. With no frontier left inside the zone, the
exploration ends as it does on a fully explored map.

0.7 m is `go2_nav::entry_depth(robot_radius)`: the robot radius (0.35), plus
`ENTRY_DEPTH_PAST_RADIUS`, the 0.25 m short of its goal at which Nav2 may
stop plus 0.1 m, so that the robot ends inside whole. A side of 1.4 m or less leaves no such point, which is why
the dashboard asks for 1.5 m.

On the physical robot the zone must also lie within the lab's delimited floor
(R.O.2). That floor is the state manager's `operating_area` parameter,
`[min_x, min_y, max_x, max_y]` in the shared map frame, measured from where the
robot starts its map, written as floats (`0.0`, not `0`). It is empty, and so unlimited, in simulation. No launch
for the physical robot sets it yet.

To try it without the dashboard, with one robot whose base is at the origin:

```bash
ros2 service call /go2_1/set_geofence go2_msgs/srv/SetGeofence \
  "{vertices: [{x: -1.0, y: -1.5}, {x: 3.0, y: -1.5}, {x: 3.0, y: 1.5}, {x: -1.0, y: 1.5}]}"
ros2 topic echo /go2_1/geofence --once       # or /geofence for a robot without a namespace
ros2 service call /go2_1/set_geofence go2_msgs/srv/SetGeofence "{vertices: []}"   # removes it
```

In RViz, the global costmap shows everything outside the rectangle as lethal
once the robot is inside.

## Slopes (R.F.28)

`state_manager` tells which way the robot crosses a slope and sends it in
`RobotState.slope`: `SLOPE_FLAT`, `SLOPE_UP` or `SLOPE_DOWN`
(`SlopeDetector`, `src/slope_detector.cpp`). The display must be refreshed at
1 Hz at least:

- the robot publishes `RobotState`, slope included, at 2 Hz;
- the backend forwards each change at once (`slope_update`), and the slope with
  every position, once a second (`robot_positions`);
- the dashboard shows « Pente montante » or « Pente descendante » on the
  robot's card in Robot stats and under its marker on the map.

A change reaches the screen within the 0.5 s between two `RobotState`s. The IMU gives the up direction in
the robot's frame, the odometry its velocity; both are smoothed over 0.5 s.

- Tilted less than 2 degrees, the robot is on flat ground.
- Walking (above 0.05 m/s) with the ground rising more than 4 degrees along its
  motion, it climbs; falling more than 4 degrees, it descends. Backing up the
  slope is climbing.
- Otherwise it keeps what it had: stopped on the slope, or turning across it
  at a waypoint. Standing up tilted after a spawn is not a slope.

To see it, from the repository root, one robot at the foot of the ramp:

```bash
docker compose down
LAUNCH_ARGS="num_robots:=1 world:=/home/ws/src/go2_sim_world/worlds/tunnels.sdf world_init_x:=44.0 world_init_y:=0.0" ROBOT_IDS=go2_1 docker compose up -d
docker compose logs -f robot   # until "[go2_1] All set, ready to explore!"
```

Open <http://localhost:8080>, Robot stats or Carte, then send it up, and once
it stands on the gallery, down. The gallery is not explored yet, so the
dashboard would refuse those waypoints: send them from the robot container.

```bash
docker compose exec robot bash -lc 'source /home/ws/install/setup.bash && ros2 service call /go2_1/follow_trajectory go2_msgs/srv/FollowTrajectory "{robot_id: go2_1, waypoints: [{x: 47.0, y: 0.0}, {x: 52.0, y: 0.0}, {x: 57.0, y: 0.0}, {x: 62.0, y: 0.0}]}"'
docker compose exec robot bash -lc 'source /home/ws/install/setup.bash && ros2 service call /go2_1/follow_trajectory go2_msgs/srv/FollowTrajectory "{robot_id: go2_1, waypoints: [{x: 57.0, y: 0.0}, {x: 52.0, y: 0.0}, {x: 47.0, y: 0.0}, {x: 44.0, y: 0.0}]}"'
```

« ▲ Pente montante » shows from x = 46.4 to the top, « ▼ Pente descendante »
on the way down. The raw value (0 flat, 1 up, 2 down) and its rate:

```bash
docker compose exec robot bash -lc 'source /home/ws/install/setup.bash && ros2 topic echo /go2_1/state --field slope'
docker compose exec robot bash -lc 'source /home/ws/install/setup.bash && ros2 topic hz /go2_1/state'
```

## Obstacles that appear during a mission

R.F.18 adds obstacles mid-mission, from the dashboard or by hand in the lab. In
simulation, `/spawn_obstacle` adds them, or a drag from the Gazebo window's
Resource Spawner panel ([README](../README.md#adding-obstacles-during-a-mission)).
SLAM keeps an obstacle in its map after it is moved or removed, so move them
around under `nav.launch.py`. The mission layer is not told; the robot sees
them through its lidar:

```
/scan, 0.30 to 0.75 m, and the Velodyne cloud, 0.20 to 0.75 m, feed all three:
  local costmap, 5 Hz   ->  MPPI, 10 Hz      bends the trajectory away
  global costmap, 1 Hz  ->  planner, 1 Hz    routes the path round
  collision monitor                          last resort, slows or stops
```

The mission stays `EXPLORING`. If the obstacle blocks the goal, Nav2 fails it
and the explorer sets that frontier aside.

Three settings in `nav2_params.yaml` make the robot swing round an obstacle
instead of stopping and then turning; their comments there say why:

- **`inflation_radius: 1.0`** in both costmaps, was 0.55: MPPI gets a cost
  slope to steer by from about 1 m out.
- **The Velodyne cloud from 0.20 m** in both costmaps, besides `/scan`, so
  obstacles under the scan's 0.30 m band are planned around. Its range is 3 m
  locally, 1.5 m globally.
- **A flat obstacle layer** in the local costmap, instead of a voxel layer.

A 2 Hz global costmap and `temperature: 0.15` were tried and reverted: neither
shortened the pause of about 1 s while the robot picks a side, and the second
made it fall once.

Of MPPI's critics only `PathFollowCritic` has changed, its weight from 5 to 15
with `vx_std` halved to 0.1, on 12 November 2026, for speed: as shipped MPPI
asked for a median 0.16 m/s whatever `vx_max` allowed, and at that speed the
robot trots more than it walks up a slope. Measured, on the flat with the
settings changed on a running controller:

| | as shipped | now |
|---|---|---|
| flat floor, mid-leg: asked, made | 0.16, 0.13 to 0.16 m/s | 0.23, 0.20 to 0.23 m/s |
| over a `tunnels.sdf` hill, 10.8 m in three goals | 98 s | 70 s |
| up its 7 degree slope, a goal half-way; down it | 0.08; 0.14 m/s | 0.10; 0.19 m/s |
| `obstacle_trial`, leads 1.0 to 2.0 m: passed, longest stop, leg | 6 of 6, 0.8 s, 45 to 55 s | 5 of 5, 0.5 s, 34 to 43 s |

`wz_std` stays at 0.4: at 0.2 the robot stood still for more than a second
before picking a side in 2 legs of 11.

### Measuring it

`obstacle_trial` drives the robot, drops an obstacle in its path, and scores
the dodge against Gazebo's ground truth. Each trial then drives back with no
obstacle, as a control. Use `nav.launch.py`; SLAM would keep each removed box
in its map.

```bash
ros2 launch go2_bringup nav.launch.py map:=src/go2_nav/maps/arena.yaml rviz:=false
A=$(ros2 pkg prefix --share go2_sim_world)/worlds/arena.sdf
ros2 run go2_sim_tools obstacle_trial --world $A --lead 1.0 1.5 2.0 --offset 0.0 0.15 --repeat 2
ros2 run go2_sim_tools obstacle_trial --world $A --random --repeat 10 --lead 1.0 2.0 \
  --offset -0.3 0.3 --shape box cylinder
ros2 run go2_sim_tools obstacle_trial --world $A --random-route --repeat 4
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