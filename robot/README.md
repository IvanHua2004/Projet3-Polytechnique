# Robot

ROS 2 Jazzy workspace for the Unitree Go2, running in Docker. Includes the CHAMP
gait controller, Gazebo Harmonic simulation, mapping with slam_toolbox, and
autonomous navigation with Nav2.

Everything runs through Docker Compose, so any editor works.

| | |
|---|---|
| ROS 2 | Jazzy Jalisco |
| Ubuntu | 24.04 Noble, inside the container |
| Simulator | Gazebo Harmonic, gz sim 8 |
| Language | C++17, `ament_cmake` packages |
| Build tool | colcon |

Gazebo Classic is gone. Any tutorial mentioning `gzserver`, `spawn_entity.py` or
`libgazebo_ros_*.so` is for the old simulator and does not apply here. Look for
Gazebo Harmonic or `gz sim` instead.

## What you need on your machine

- Docker with the Compose plugin
- Linux with X11, for the Gazebo and RViz windows
- A working GPU driver. Gazebo Harmonic renders with `ogre2` and needs real
  OpenGL. Software rendering works but is slow and often shows a black Gazebo
  window. See Rendering and performance.
- An editor. Anything works. See the editor note under Development.

Nothing else. No ROS install on the host, no Gazebo on the host. Everything
lives in the container.

## First time setup

Run this once per host reboot so the container can open windows on your display:

```bash
xhost +local:
```

Generate your `.env`. This records your user id, and your GPU group ids if you
have a GPU, so the container writes files you own and can actually use your
graphics card:

```bash
cd robot
{ printf 'UID=%s\nGID=%s\n' "$(id -u)" "$(id -g)"
  if [ -e /dev/dri/renderD128 ]; then
    printf 'COMPOSE_FILE=docker-compose.yml:docker-compose.gpu.yml\n'
    printf 'RENDER_GID=%s\n' "$(getent group render | cut -d: -f3)"
    printf 'VIDEO_GID=%s\n'  "$(getent group video  | cut -d: -f3)"
  else
    printf 'COMPOSE_FILE=docker-compose.yml\n'
  fi; } > .env
```

Docker Compose reads `.env` automatically, so this is a one-off, and it is why
none of the commands in this file need `-f` flags. Do not skip it. Three things
depend on it:

- `UID` and `GID`. Bash does not set `GID` at all and makes `UID` readonly, so
  passing them on the command line does not work. Without them the container
  falls back to uid 1000, which is wrong for anyone whose account is not 1000
  and leaves root-owned files in `ws/build` and `ws/install`. If that already
  happened: `sudo chown -R $USER:$USER ws`.
- `COMPOSE_FILE`. Selects hardware rendering when you have a GPU. The snippet
  detects this for you.
- `RENDER_GID` and `VIDEO_GID`. `/dev/dri/renderD128` is owned by `root:render`
  with mode 660, so mounting the device is not enough on its own; the container
  user has to be in that group. These ids differ between machines. Get them
  wrong and GL silently falls back to software rendering with nothing in the
  logs to tell you.

Check it worked once the container is up:

```bash
docker compose exec robot glxinfo -B | grep "OpenGL renderer"
```

If that says `llvmpipe` you are on software rendering. If it names your actual
graphics card, you are set.

Build the image and start the container:

```bash
docker compose up -d
```

The first build downloads several gigabytes and takes a while. After that the
container starts in seconds.

Build the workspace:

```bash
docker compose exec robot bash
colcon build --symlink-install
source install/setup.bash
```

That `source` is needed only this once, because the workspace did not exist when
the shell opened. Every shell you open from now on sources it for you.

## Every day use

The container keeps running in the background. Every terminal you work in
starts with the same two lines, and nothing else:

```bash
cd robot
docker compose exec robot bash
```

ROS and your built workspace are both sourced automatically by that shell. You
do not need to run `source install/setup.bash`. The one exception is a shell you
opened *before* creating a brand new package: it will not know about the new
package until you re-source or, more simply, open a fresh shell.

### Why you need several terminals

ROS programs do not exit. `ros2 launch` runs until you press Ctrl-C, printing as
it goes, so it owns that terminal for as long as the simulation is up. Teleop is
the same: it sits there reading your keystrokes. Neither gives you a prompt
back, so anything else you want to do needs its own terminal. It is the same
reason you would not run a web server and `curl` in one window.

A normal session is three terminals, each opened with the two lines above:

| Terminal | Command | Lifetime |
|---|---|---|
| 1, the simulation | `ros2 launch go2_bringup sim.launch.py` | left running for hours |
| 2, driving | `ros2 run teleop_twist_keyboard teleop_twist_keyboard` | left running, needs keyboard focus |
| 3, looking | `ros2 topic echo`, `ros2 node info`, `rviz2` | free prompt, used constantly |

Terminal 2 only sends movement while its window has focus, because it reads raw
keystrokes. Click on it before pressing keys.

Once you are writing code, terminal 2 usually becomes your build-and-run window
instead: Ctrl-C your node, `colcon build --packages-select <pkg>`, run it again.
Terminal 1 stays up the whole time. You do not restart the simulator to test a
change, which saves a lot of waiting.

Quick checks that the environment is alive:

```bash
ros2 topic list      # ROS is sourced
rviz2                # RViz opens
gz sim --versions    # reports 8.x
```

If a window hangs on "not responding", re-run `xhost +local:` on the host, not
in the container.

### Shutting down

From `robot/`:

```bash
docker compose down       # stops and removes the container
docker compose stop       # same, but keeps it for a faster restart
```

Either one kills every process inside the container, including the Gazebo
instances that ignore Ctrl-C, which is why this is the reliable way to stop.
Ctrl-C in your terminals first is optional. Use `docker compose restart robot`
instead when you want a clean slate but intend to keep working.

Nothing is lost either way. Your source, and `build`, `install` and `log`, live
on the host and are only bind-mounted in.

If you do stop things by hand rather than shutting the container down, confirm
nothing survived before relaunching:

```bash
pgrep -c -f "gz sim"      # expect 0
```

### Ctrl-C does not always kill everything

Pressing Ctrl-C on `ros2 launch` asks its children to stop, and Gazebo regularly
ignores that. You will see it in the log as:

```
[ERROR] [gazebo-1]: process[gazebo-1] failed to terminate '5' seconds after
receiving 'SIGINT', escalating to 'SIGTERM'
```

Sometimes even that is not enough, and a Gazebo server, a
`robot_state_publisher` and the EKF nodes stay alive after your prompt comes
back. Launch again and now two simulations are running at once, fighting over
the same topic names.

The symptoms look contradictory rather than obviously fatal:

- `/clock` publishes normally, so the simulation looks alive
- `/joint_states`, `/imu/data` and `/odom` are all silent
- `ros2 control list_controllers` reports both controllers `active`
- the robot is visible in Gazebo but ignores everything

Your bridges and controllers attached to one Gazebo instance while the robot
lives in another. Nothing is broken, there are just two of everything.

Check for it whenever the simulation behaves impossibly:

```bash
pgrep -c -f "gz sim"        # expect 1 while running, 0 when stopped
pgrep -af "ros2 launch"     # expect one line, not several
```

The reliable fix is to restart the container, which clears every stray process
at once:

```bash
docker compose restart robot
```

Your shells stay usable, but anything they were running is gone, so relaunch in
terminal 1. Do this before debugging any "impossible" behaviour, rather than
after.

## Running

In terminal 1, pick one of these. They are alternatives, not steps, and each one
already starts the simulator:

```bash
ros2 launch go2_bringup sim.launch.py     # simulation only
ros2 launch go2_bringup slam.launch.py    # simulation plus live mapping
ros2 launch go2_bringup nav.launch.py map:=src/go2_nav/maps/arena.yaml
```

Each of those is a world plus one robot. For more than one robot you start the
two halves yourself; see "Running more than one robot".

These arguments work on all three:

| Argument | Default | Meaning |
|---|---|---|
| `rviz` | `false` on `sim`, `true` on `slam` and `nav` | Open RViz |
| `gui` | `true` | Open the Gazebo window. Set false to run headless |
| `world` | `go2_sim_world/worlds/arena.sdf` | Path to the Gazebo world |
| `namespace` | *empty* | Put the robot under `/robot1` and so on. Empty reproduces the un-namespaced graph exactly. See "Running more than one robot" |
| `disable_d455` | `true` | Leave out the RealSense depth camera |
| `disable_lidar_l1` | `true` | Leave out the 4D Lidar L1 |
| `disable_velodyne_lidar` | `false` | Leave out the Velodyne. SLAM needs it |

Use `gui:=false` to run without a display, for CI or over plain SSH. Do not
unset `DISPLAY` instead: with no display reachable, the Gazebo window aborts and
takes the physics server down with it.

The default world is `go2_sim_world/worlds/arena.sdf`, a bounded 12 m by 10 m
room with three interior walls and four free-standing obstacles. The vendored
`default.sdf` is an open 100 by 100 m ground plane with five obstacles and no
walls; SLAM has nothing to match scans against there, AMCL cannot localise in
the resulting map, and frontier exploration would never terminate because the
boundary between free and unknown space never closes. It is still reachable:

```bash
ros2 launch go2_bringup sim.launch.py \
  world:=$(ros2 pkg prefix --share unitree_go2_description)/worlds/default.sdf
```

### Driving the robot

In terminal 2. The package and the executable have the same name, so it appears
twice, and leaving one out is the most common mistake here:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

It prints its key layout on start. The `u i o / j k l / m , .` block moves the
robot, `k` stops, `q` and `z` change speed. It only sends commands while that
terminal has focus.

Teleop starts at 0.5 m/s, which is the fastest this gait handles. Press `z` two
or three times before driving; the robot is much more stable slow. The default
world has boxes and cylinders in it, and hitting one at speed topples the robot.

Falling over is normal for a legged robot, not a sign of a broken setup. There
is no get-up behaviour, so restart terminal 1 to respawn it. Do not use Gazebo's
world reset service instead: a reset restores the world to its original state,
and since the robot is added afterwards by `ros_gz_sim create`, resetting
deletes it.

If nothing moves, work down the chain from terminal 3:

```bash
ros2 topic echo /cmd_vel              # while pressing keys, is teleop sending?
ros2 control list_controllers         # are both controllers active?
ros2 topic echo /odom/ground_truth --once   # has it fallen? z 0.30 up, 0.10 down
```

A `z` near 0.10 means the robot is lying on the ground, where it still twitches
its legs and drifts slowly, which reads as nothing moving.

## Web dashboard bridge

The buttons on the website run missions here. The robot serves no HTTP and
knows nothing about the website: it runs **rosbridge**, which exposes its ROS
graph over a WebSocket on port 9090, and the website backend is a client of it
through **roslibpy**.

```
dashboard --POST /api/mission/start--> backend :5050
                                          |  roslibpy: call /go2/start_mission
                                          v  (go2_msgs/srv/StartMission)
                                  rosbridge :9090
                                          |
                                          v
                                   node_controller --answers--> {success, message}
                                     |         ^
     ros2 launch go2_self_exploration          | /algorithm_state
          frontier_exploration.launch.py       |
                                     v         |
                         frontier_explorer_node --goals--> Nav2 --> /cmd_vel

node_controller --> /go2/robot_state --> rosbridge --> backend --"state_update"--> dashboard
                                                       roslibpy: subscribed to /go2/robot_state
```

Every command gets an answer. The backend turns it into the HTTP status the
dashboard sees: 200 when the robot accepted, 409 with the reason when it
refused, 503 when rosbridge could not be reached.

It comes up with the simulation, rosbridge included. The exploration needs a
map and Nav2 as well, so start the launch file that brings up both:

```bash
ros2 launch go2_bringup exploration.launch.py
```

The website has to be running too, in another terminal on the host:

```bash
cd website && docker compose up -d
```

Then open <http://localhost:8080>, pick the robots, and press "Lancer la
mission". The Go2 card turns "En mission" and the robot explores the arena while
the map grows in RViz; "Terminer la mission" stops it.

The backend looks for rosbridge at `host.docker.internal:9090`, which is this
machine: `website/docker-compose.yml` maps that name to the host, because this
container runs with `network_mode: host`. A robot on another machine is an
environment variable on the backend, `ROSBRIDGE_HOST=192.168.1.20`, and
`rosbridge_port:=` moves the port on this side.

Turn the bridge off when you want `/cmd_vel` to yourself, for teleop or for a
measurement nothing else may disturb:

```bash
ros2 launch go2_bringup sim.launch.py web_bridge:=false
```

### The two services

`node_controller` serves them, and they can be called without any website,
which is the quickest way to tell a robot problem from a backend one:

```bash
ros2 service call /go2/start_mission go2_msgs/srv/StartMission "{algorithm_id: frontier_exploration}"
ros2 service call /go2/stop_mission  go2_msgs/srv/StopMission  "{}"
```

They always live under `/{robot_id}/`, and so does `robot_state`, which is what
lets one rosbridge and one backend serve several robots. `robot_id` is the
robot's namespace, or `go2` when it has none. Only this mission interface is
prefixed that way: `cmd_vel`, `odom` and the algorithm follow the namespace, so
the default launch keeps them at the root where SLAM and Nav2 expect them.

| Launch | Mission interface | Driving |
|---|---|---|
| `sim.launch.py` | `/go2/start_mission`, `/go2/robot_state` | `/cmd_vel` |
| `sim.launch.py namespace:=robot1` | `/robot1/start_mission`, `/robot1/robot_state` | `/robot1/cmd_vel` |

The backend addresses the robots listed in `ROBOT_IDS`
(`website/backend/constants/server.py`, or the `ROBOT_IDS` environment variable,
comma separated).

| Call | Answer |
|---|---|
| start, all fine | `success: true`, "Mission 'frontier_exploration' accepted" |
| start, unknown algorithm | `success: false`, with the ids it knows |
| start, another robot's id | `success: false`. An empty id means "whichever robot you are" |
| start, mission already running | `success: false` |
| stop | always `success: true`, saying whether a mission was running |

Accepted is not started. The dashboard's button works from the first second,
but the robot's legs have no controller until `joint_group_effort_controller`
is spawned, and a gait nothing executes throws the robot over once it catches
up. So an accepted mission is held until that controller is active, and, for
an algorithm that uses Nav2, until Nav2's `navigate_to_pose` server is up, then
launched. The dashboard learns it is moving from `/robot_state`, not from the
answer.

### Adding an algorithm

An algorithm is a package with a launch file, plus one line in
`go2_controller/include/go2_controller/algorithms.hpp`, then a rebuild of
`go2_controller`. The rest of `node_controller` never changes:

```cpp
inline const std::map<std::string, Algorithm> ALGORITHMS = {
  {"frontier_exploration", {"go2_self_exploration", "frontier_exploration.launch.py", true}},
  {"my_algorithm", {"my_package", "my_algorithm.launch.py", false}},
};
```

The last field says whether the algorithm drives through Nav2. It decides what
`node_controller` waits for before launching it and how it stops the robot:

| | `uses_nav2 = false` | `uses_nav2 = true` |
|---|---|---|
| Waits for | `joint_group_effort_controller` | that, and Nav2's `navigate_to_pose` server |
| Stops the robot with | a zero `cmd_vel` | a zero `cmd_vel` and the cancellation of every Nav2 goal |

Cancelling matters because a Nav2 algorithm never drives the robot itself: it
hands goals to Nav2, and Nav2 keeps driving to the last one after the algorithm
is gone, overwriting a zero `cmd_vel` on its next cycle. `node_controller`
cancels before the SIGINT, after the algorithm exits, and when it crashes.

The launch file takes two arguments, `robot_id` and `namespace`, which
`node_controller` passes on.

The id travels in `StartMission`'s `algorithm_id`. The backend picks one today
rather than letting the dashboard choose; see `DEFAULT_ALGORITHM_ID` in
`website/backend/constants/mission.py`.

Two things an algorithm owes the rest of the system:

- **Publish `go2_msgs/RobotState` on `algorithm_state`**, never on
  `robot_state`. `node_controller` is the only publisher of `robot_state`: it
  relays what the algorithm says (`EXPLORING`, `RETURNING`, `IDENTIFYING`) and
  adds what only it knows: `IDLE` once the algorithm is stopped, and `ERROR` if
  the robot never became drivable or the algorithm exited on its own. An
  algorithm that finishes by itself publishes `IDLE` before exiting, or its exit
  is taken for a crash: `ros2 launch` returns 0 even when its node dies, so the
  exit code cannot tell.
- **Exit on SIGINT within a second.** `node_controller` signals the whole
  process group and resorts to SIGKILL after `stop_grace_period`. Halting the
  robot is `node_controller`'s job, so rclcpp's default handler is enough.

### Why node_controller exists when rosbridge does

rosbridge exposes topics, services and actions; it cannot start or stop a
process. Launching an algorithm, holding it until the robot can walk, and
killing its process group on stop is what `node_controller` does, and it is
all it does. It runs during every mission, so it is C++ like the rest.

| File | Role |
|---|---|
| `include/go2_controller/algorithms.hpp` | which launch file each algorithm id starts |
| `src/algorithm_process.cpp` | starts `ros2 launch` in its own process group, stops it (SIGINT, then SIGKILL after `stop_grace_period`), tells when it exited |
| `src/node_controller.cpp` | the services, the relay from `algorithm_state` to `robot_state`, the wait for the joint controller and Nav2, halting the robot |
| `src/main.cpp` | takes SIGINT and SIGTERM itself, so the zero velocity still goes out on shutdown |

The child process only calls `setpgid` and `execvp` between `fork` and `exec`:
the node already runs DDS threads, and anything else there, a log line or an
allocation, can deadlock on a lock one of those threads held.

### What rosbridge lets through

Only what the backend uses: calls to `/*/start_mission` and `/*/stop_mission`,
and subscriptions to `/*/robot_state`. Publishing on any topic, calling any other
service and touching parameters are refused. This container listens on the
host's network interfaces, so without the filter anyone who can reach port 9090
could publish `/cmd_vel` and drive the robot.

The lists are the `services_glob`, `topics_sub_glob`, `topics_pub_glob` and
`params_glob` arguments of the rosbridge include in `sim.launch.py`. When a
backend feature needs a new topic or service, add it there, or rosbridge
refuses it and the backend reports the robot as not answering. An empty list
`""` means "allow everything", not nothing; `"[]"` is what refuses all.

### When nothing happens

Work down the chain:

```bash
# 1. are rosbridge and the controller in the graph?
ros2 node list | grep -E "rosbridge|node_controller"

# 2. does the robot answer on its own, with no website involved?
ros2 service call /go2/stop_mission go2_msgs/srv/StopMission "{}"

# 3. did the backend reach rosbridge? Look for "Connected to the robot's
#    rosbridge". A 503 from the dashboard means it did not.
docker logs -f website-backend-1

# 4. is the algorithm actually driving?
ros2 action list                # /navigate_to_pose must be there
ros2 topic echo /cmd_vel        # non zero during a mission, 0.0 after
ros2 topic echo /algorithm_state  # what the algorithm says
ros2 topic echo /go2/robot_state  # what the backend gets: 1 EXPLORING, 0 IDLE
```

## Navigating

Nav2 was run end to end for the first time on 11 September 2026, on the arena
world with hardware rendering at a real time factor near 0.95. Before that it had
only been written, and `nav.launch.py` could not run at all because no map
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

### Watching it work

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
structure described under "How slam_toolbox actually builds it": watch it snap
into a new shape when a loop closure fires. Both are silent unless something is
running, which is normal and not a symptom.

`/local_costmap/voxel_grid` does publish a genuine 3D voxel grid at 5 Hz, but
Jazzy ships no RViz display for `nav2_msgs/msg/VoxelGrid`, so the data is there
and the viewer is not.

### Autonomous exploration

`go2_self_exploration` explores on its own: it looks for frontiers, the free
cells next to unknown ones in `/map`, and sends the most useful one to Nav2 as
a goal, again every second, until none is left. It is a mission algorithm, so
`node_controller` starts and stops it; it serves no service itself.

```bash
ros2 launch go2_bringup exploration.launch.py
```

Wait until the robot is standing, then press "Lancer la mission" on the
dashboard, or call the service directly:

```bash
ros2 service call /go2/start_mission go2_msgs/srv/StartMission "{}"
ros2 service call /go2/stop_mission  go2_msgs/srv/StopMission  "{}"
ros2 topic echo /go2/robot_state
```

When no reachable frontier remains, the explorer publishes `IDLE` and exits,
and `node_controller` reports the mission as finished. For a headless run, use
`gui:=false rviz:=false`.

To watch the map grow and the goals it picks:

```bash
rviz2 -d /opt/ros/jazzy/share/nav2_bringup/rviz/nav2_default_view.rviz --ros-args -p use_sim_time:=true
```

### Checking it is healthy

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

### When a goal fails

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

### What was measured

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

### Settings that navigation depends on, and why

Four values are set the way they are for reasons that are not obvious from the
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
the real wall at 5 m, and the SLAM map fills with isolated occupied cells on open
floor. Nav2 inflates each one into a 0.35 m disc of untraversable cost, which is
how you end up with the planner reporting no valid path from the middle of an
empty room.

**Velocity limits below the gait ceiling.** MPPI and the velocity smoother are
set to 0.2, 0.15 and 0.35, roughly two thirds of what `gait.yaml` allows, with
accelerations halved. Driving at the ceiling, especially with strafe and yaw
applied together, puts the robot on its back. That is worth knowing not because
falling is dramatic but because of what it does to the diagnosis: a robot on its
back points the Velodyne at the sky, so `/scan` goes to nonsense and every
downstream symptom points somewhere other than the cause.

## Random test environments

R.C.3: the world must be generatable at random, with at least three interior
walls, and two successive generations must differ visibly.

`arena.sdf` stays the default everywhere. Random worlds are opt-in.

### Testing it

**Simulator only.** Two launches, no container restart between them. That is the
R.C.3 demo:

```bash
ros2 launch go2_bringup sim.launch.py randomize:=true
ros2 launch go2_bringup sim.launch.py randomize:=true
```

**With mapping and Nav2.** `slam.launch.py` takes the same argument:

```bash
ros2 launch go2_bringup slam.launch.py randomize:=true
```

That is the whole stack: slam_toolbox builds the map as the robot drives, and
Nav2 plans on it. `SmacPlanner2D` runs with `allow_unknown: true`, so a goal
works immediately -- the robot does not have to explore the room first.

Pick the goal from the world, not from habit: a fixed coordinate lands inside a
random crate often enough to look like a planner bug. `go_to.py` picks for you,
and refuses a bad point instead of letting Nav2 answer `208` with no reason:

```bash
W=/home/ws/worlds_generated/generated.sdf
ros2 run go2_nav go_to.py --world $W --suggest      # reachable points
ros2 run go2_nav go_to.py --world $W --x -3.1 --y 0.5
```

```
go_to: (-3.10, 0.50) is reachable
go_to: (-3.1, 0.5) reached
```

A point it will not send, and why:

```
go_to: (-0.34, -2.49) is inside crate_4, or within the 0.35 m footprint the
       planner keeps around it
go_to: refusing to send this goal. Run --suggest for points that work.
```

It exits non-zero on anything but `reached`, so it scripts. `--world` only
chooses and checks the point; nothing confirms it is the world Gazebo loaded, so
pass the one that is running. Drop `--world` to send unchecked, which is what
the physical robot needs.

The same works on `arena.sdf`, and RViz's *2D Goal Pose* button and a raw
`ros2 action send_goal /navigate_to_pose ...` both still do the job unaided.

`nav.launch.py` pins `randomize` off. It loads `arena.yaml`, a map of
`arena.sdf`, so a random world would leave AMCL matching against somewhere else
with nothing in the logs to say so. To navigate a random world with a saved map,
tour it with `map_world.py` first; to navigate one right now, use
`slam.launch.py` as above.

**Several robots.** Declare every spawn point, or a robot at a fixed offset
lands inside an obstacle in about a third of worlds:

```bash
ros2 run go2_sim_world generate_world.py --spawn 0,0 --spawn 2.5,0 \
  --output /home/ws/worlds_generated/multi.sdf

ros2 launch go2_bringup world.launch.py world:=/home/ws/worlds_generated/multi.sdf
ros2 launch go2_bringup robot.launch.py namespace:=robot1 world_init_x:=0.0
ros2 launch go2_bringup robot.launch.py namespace:=robot2 world_init_x:=2.5
```

**Two worlds side by side**, to compare files, not windows:

```bash
ros2 run go2_sim_world generate_world.py --output /home/ws/worlds_generated/a.sdf
ros2 run go2_sim_world generate_world.py --output /home/ws/worlds_generated/b.sdf
```

### Keeping a world you like

The entrypoint rewrites `generated.sdf` at every container start, and
`randomize:=true` regenerates it too. Anything left at that one path is lost.

**Keep the seed**, not the file. It is in the header, and `seed:=` rebuilds that
world byte for byte on `sim.launch.py` and `slam.launch.py`:

```bash
grep -m1 seed /home/ws/worlds_generated/generated.sdf   # seed  243097215
ros2 launch go2_bringup slam.launch.py randomize:=true seed:=243097215
```

So the seed is the whole record: nine digits in an issue, a weekly report or a
`Tests.pdf` procedure let anyone reproduce your world exactly, with no file to
attach. `generate_world.py --seed N` writes it to disk if you need the file
itself. Any name other than `generated.sdf` survives restarts, but
`worlds_generated/` is gitignored, so it stays on your machine.

**To share one**, copy it into `go2_sim_world/worlds/`, which is tracked and
installed, then rebuild. It stops being a random world and becomes a fixture
like `arena.sdf` -- right for a reproducible demo, wrong for R.C.3, which asks
that the world be generatable on demand. Drop the "do not commit" line from its
header if you do.

### What the generator guarantees

Random placement alone seals off pockets, and an unreachable corner looks like a
planner fault for an hour before anyone suspects the world. So each candidate is
rasterised at 0.05 m and flood filled from the spawns, padded by the 0.35 m
robot radius, then rejected unless:

| | |
|---|---|
| Interior walls | at least 3, excluding the four bounds |
| Reachable | 100% of the free floor, from every declared spawn |
| Free area | at least 60 m² (`arena.sdf` has 83.6) |
| Spawn clearance | 1.5 m at each spawn |
| Obstacle separation | 1.2 m between any two free-standing obstacles |

The last one is not cosmetic. Flood fill walks around a pinch point, so a pair of
crates 0.4 m apart passes every check above, and the robot meets the problem only
when Nav2 declines a route through it. 1.2 m is `MIN_CORRIDOR`, the same figure
that keeps interior walls short of the far side, and it leaves 0.5 m of traversable
floor once both footprints are inflated. Obstacles may still sit against a wall,
which is realistic and worth testing.

Measured over 300 seeds, the median layout passes on the first try and the worst
took 13, against a cap of 200. Past the cap it exits non-zero and names the
constraint that kept failing. The separation costs almost nothing, because a
rejection re-rolls one shape rather than the layout: mean attempts went from 2.1
to 2.2. It spreads four obstacles from 3.08 m apart to 3.64 m on average.

### Why only boxes and cylinders

`pointcloud_to_laserscan.yaml` keeps returns between 0.30 m and 0.75 m above
`base_footprint`. An obstacle must reach about 0.8 m to be seen; below 0.30 m it
is solid but invisible, and the robot walks into something absent from the map.
Flat and convex faces give a steady return, while a sphere or a cone gives the
lidar a narrow arc that changes width with range, which SLAM smears. Meshes would
serve, but the only ones here are robot parts and the Fuel cache is empty.

Everything is static: a 15 kg robot shifts anything that is not, which would
invalidate the no-contact measurement R.F.5 needs. Obstacles that move belong to
R.F.18.

## Running more than one robot

`sim.launch.py` is a world plus one robot. Those are separate launch files
underneath, because the world is a singleton: one physics server, and exactly one
publisher on `/clock`. Bridge the clock per robot and two bridges fight over
simulation time, which reads as a simulator running at half speed.

```bash
ros2 launch go2_bringup world.launch.py
ros2 launch go2_bringup robot.launch.py namespace:=robot1
ros2 launch go2_bringup robot.launch.py namespace:=robot2 world_init_x:=2.5
```

With `namespace:=robot1`, everything the robot owns moves under `/robot1/`:
topics, the Gazebo topics behind them, TF frames, and the controller manager.

| | |
|---|---|
| ROS topics | `/robot1/cmd_vel`, `/robot1/velodyne_points/points`, … |
| Gazebo topics | the same strings, set from the xacro |
| TF frames | `robot1/base_link`, `robot1/odom`, … |
| Controllers | `/robot1/controller_manager` |

`map`, `/clock`, `/tf` and `/tf_static` stay global on purpose. TF in particular:
`tf2_ros` publishes on the absolute `/tf`, so a namespace does not split it, and
one tree with prefixed frames is what we want — Nav2 and RViz can then see every
robot at once. Two robots produce one tree rooted at `map` with a branch each.

**The default is no namespace**, and that is deliberate: `namespace:=""`
reproduces the un-namespaced graph exactly, so `slam.launch.py` and
`nav.launch.py` keep working while `go2_nav` has not been namespaced yet.

Gazebo refuses two models with the same name. `robot_name` follows the namespace
unless you set it, so the commands above already give each robot its own.

### Driving them independently

Each robot listens on its own `/robotN/cmd_vel`, which is the whole point.

```bash
# one terminal per robot
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -r cmd_vel:=/robot1/cmd_vel
```

Teleop reads raw keypresses and only sends while its own window has focus, so
two of them let you drive each robot in turn, not both at once. Slow down before
driving, for the reason given under "Driving the robot".

For genuinely simultaneous motion, publish directly:

```bash
ros2 topic pub -r 10 /robot1/cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.15}}" &
ros2 topic pub -r 10 /robot2/cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: -0.10}, angular: {z: 0.2}}" &
```

The Go2 is omnidirectional, so three fields matter. The ceilings are the gait
limits from `gait.yaml`, which CHAMP clamps to anyway:

| Field | Motion | Gait ceiling |
|---|---|---|
| `linear.x` | forward and back | 0.3 m/s |
| `linear.y` | strafe | 0.25 m/s |
| `angular.z` | turn on the spot | 0.5 rad/s |

Sending each robot its own Nav2 goal would be the real answer, but `go2_nav` is
not namespaced yet, so `slam.launch.py` and `nav.launch.py` still address a
single un-namespaced robot.

### Checking the isolation is real

Namespacing fails quietly, so check it.

```bash
# nothing should leak out of a namespace, beyond the deliberately global names
ros2 topic list | grep -vE '^/(robot[0-9]+/|clock|tf|tf_static|parameter_events|rosout|diagnostics)'

# each robot needs its own Gazebo topics, not just its own ROS topics
gz topic -l | grep -E 'imu|velodyne|foot_contacts'

# sensor frame ids must match the TF frames, not the bare link names
ros2 topic echo /robot1/velodyne_points/points --once --field header
ros2 run tf2_tools view_frames          # one tree, one branch per robot

ros2 control list_controllers -c /robot1/controller_manager
```

Then the one that actually matters, because it is the failure everything else
only hints at: drive one robot and watch the other.

```bash
ros2 topic pub -r 10 /robot1/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.15}}"
ros2 topic echo /robot2/cmd_vel                       # must stay silent
ros2 topic echo /robot2/odom/ground_truth --once      # must not move
```

Measured on 16 September 2026: robot1 covered 1.26 m while robot2 moved 0.08 mm,
which is numerical noise, and `/robot2/cmd_vel` never carried a message.

### Why this took a patch to the description

Namespacing the ROS side alone is not enough, and the failure is quiet rather
than loud: both robots would still publish to the same Gazebo topics, and they
would simply move together.

The Gazebo topic names and the `gz_frame_id` values are baked into the xacro —
eleven topics across four files. Two robots spawned from one description
therefore shared `imu/data`, `velodyne_points`, the four foot contact sensors and
the rest. Patch 4 threads a `namespace` argument through the description so each
robot gets its own.

`gz_frame_id` matters just as much and is easier to miss. `robot_state_publisher`
has a `frame_prefix` parameter that turns URDF link `velodyne` into TF frame
`robot1/velodyne`, but Gazebo stamps the bridged sensor message independently. Get
one and not the other and the cloud arrives in a frame TF never heard of, so no
sensor transform resolves, and the symptom surfaces in SLAM, far from its
cause. Link and joint names themselves stay unprefixed: Gazebo already
scopes those by model name.

### Parameter files and the namespace trap

A parameter file keyed by a bare node name does not apply to that node inside
a namespace. `controller_manager:` matches `/controller_manager` and nothing
else; under `/robot1` the file is silently ignored in full.

This bit two vendored files. The EKF configs were the worse case: under a
namespace `footprint_to_odom_ekf` came up with `odom0` and `imu0` unset,
`frequency` back at the 30 Hz default and `two_d_mode` false, so it published
nothing at all while `odom/raw` fed it at 50 Hz. Nothing in the logs says "your
parameter file did not match".

All six parameter files on this path now use the `/**/` wildcard, which matches
both the bare and the namespaced node:

```yaml
/**/controller_manager:      # not  controller_manager:
  ros__parameters:
```

`gait.yaml`, `joints.yaml` and `links.yaml` already used `/**:`. `ros_control.yaml`
and the two `champ_base/config/ekf/*.yaml` did not, and now do. Frame *names*
inside the EKF files cannot be wildcarded, so `robot.launch.py` overrides those
three per robot instead of duplicating the files.

If you add a parameter file, key it with `/**/` from the start.

## Development

### Folder structure

```
robot/
├── Dockerfile
├── docker-compose.yml
├── docker-compose.gpu.yml
├── entrypoint.sh
├── ros_setup.sh
└── ws/                          the colcon workspace
    ├── src/                     the only place you hand-edit
    │   ├── unitree_go2_ros2/    vendored upstream, do not modify
    │   ├── go2_bringup/         top level launch files: world, robot, sim,
    │   │                        slam, nav
    │   ├── go2_nav/             Nav2 and slam_toolbox configuration
    │   ├── go2_msgs/            robot state message and mission services
    │   ├── go2_controller/      starts and stops algorithms for the website
    │   └── go2_self_exploration/ frontier exploration, a mission algorithm
    ├── build/                   generated by colcon
    ├── install/                 generated by colcon
    └── log/                     generated by colcon
```

Only ever hand-edit files under `src/`. The other three are regenerated by
`colcon build`, are gitignored, and should never be committed. Deleting them is
always safe; see Build commands.

### Where new code goes

One package per concern, and they only talk to each other through ROS topics,
services and actions, never by including each other's headers.

| Package | Owns | Status |
|---|---|---|
| `unitree_go2_ros2` | robot description, CHAMP gait controller, Gazebo bringup | vendored, read only |
| `go2_bringup` | top level launch files, the single entry point | exists |
| `go2_nav` | Nav2 parameters, slam_toolbox parameters, maps | exists |
| `go2_msgs` | `RobotState` message and mission control services | exists |
| `go2_controller` | starts and stops algorithms for the website, over rosbridge | exists |
| `go2_self_exploration` | frontier exploration, launched by `go2_controller` | exists |

`go2_bringup` is the single command that ties everything together, which is
what satisfies R.C.2. When you add a package, it gets composed in there rather
than being launched separately.

Do not edit `unitree_go2_ros2`. If you need different behaviour from it,
override the parameter or the launch argument from `go2_bringup`. The three
patches we do carry are listed under Vendored code, and each one is a cost the
next time we update it.

### Creating a package

```bash
cd /home/ws/src
ros2 pkg create --build-type ament_cmake go2_self_exploration \
  --dependencies rclcpp geometry_msgs sensor_msgs nav_msgs
```

Then build it and check it appears:

```bash
cd /home/ws
colcon build --packages-select go2_self_exploration
source install/setup.bash     # only because the package is new to this shell
ros2 pkg list | grep go2
```

Always `ament_cmake`, never `ament_python`. We are a C++ project. Launch files
are still Python, which is normal and does not make the package a Python one.

The line is drawn at mission time. **Anything that runs while the robot is on a
mission is C++.** Offline tooling and development utilities are Python, under
the same linters as everything else: `generate_world.py` writes an SDF and never
talks to ROS at all, and `go_to.py`, `map_world.py` and `world_geometry.py` exist
to set up and inspect tests. None of them can run on the physical robot, which
has no world file to read. If one of them ever needs to run inside a control
loop, that is the signal it has crossed the line and should be rewritten.

`go_to.py` is already known to be on that path, so treat it as a prototype. It
earns its place as a test tool, but R.F.6 is obligatory and asks that "Retour à
la base" bring each robot back to its starting position, on the physical robot
as well as in simulation. That is navigating to a given pose during a mission,
so the autonomy layer will need it in C++ and will supersede this script. R.F.13
and R.F.14, both optional, would extend the same capability with operator-chosen
waypoints and a destination picked in the map.

Do not port this script when that day comes. Write the C++ node fresh against
the mission-command interface and leave `go_to.py` where it is: pointed at the
same `navigate_to_pose` action, it tells you whether Nav2 is healthy
independently of the autonomy layer, which is worth more than an ancestor to
port. Only about twenty-five lines would have transferred anyway, the action
client in `navigator.py`; the other three hundred read SDF files, which the
physical robot does not have.

### Package layout

```
go2_self_exploration/
├── package.xml            dependencies, one <depend> per package you include
├── CMakeLists.txt         targets and install rules
├── include/
│   └── go2_self_exploration/      headers, .hpp, namespaced by package
├── src/                   implementation, .cpp
├── launch/                .launch.py
├── config/                .yaml parameter files
└── test/                  unit tests
```

The `include/go2_self_exploration/` nesting is not optional. It means other packages
include your header as `#include "go2_self_exploration/explorer.hpp"`, which is what
makes the include unambiguous once several packages are on the path.

Interface packages have a smaller layout because they generate ROS 2 types
instead of compiling nodes:

```
go2_msgs/
├── package.xml            interface and build dependencies
├── CMakeLists.txt         rosidl interface generation
├── msg/
│   └── RobotState.msg     robot state and state constants
└── srv/
  ├── SelfIdentify.srv
  ├── StartMission.srv
  └── StopMission.srv
```

`go2_msgs` uses `rosidl_default_generators`, and its interfaces can be checked
after building with `ros2 interface show go2_msgs/msg/RobotState`.

Anything a launch file or another package needs at runtime has to be installed
by `CMakeLists.txt`. A common first mistake is adding a `config/` or `launch/`
directory and forgetting the install rule, then wondering why the launch file
is not found:

```cmake
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)
```

Every package you `#include` from must appear in `package.xml` as `<depend>`
and in `CMakeLists.txt` as `find_package`. If it builds on your machine but not
on a clean checkout, this is almost always why.

### Build commands

```bash
cd /home/ws

colcon build --symlink-install                    # everything, first time
colcon build --packages-select go2_self_exploration       # just one package
colcon build --packages-up-to go2_bringup         # a package and its dependencies
```

Rebuilding a package you already have needs no `source`: the shell is already
pointing at `install/`, and the new binary lands in the same place. You only
re-source, or open a new shell, after creating a package that did not exist when
the shell started.

`--symlink-install` symlinks launch files, YAML and other installed data
instead of copying, so editing a launch file or a config takes effect without
rebuilding. C++ changes still need a rebuild, always.

Use `--packages-select` while iterating. A full rebuild of the vendored CHAMP
code takes far longer than your own package does.

If a build fails in a way that makes no sense, delete the artifacts and start
again. Stale CMake caches cause more confusing errors than real bugs do:

```bash
rm -rf build install log && colcon build --symlink-install
```

### Editor setup

Generate a compile database so your editor gets real autocompletion and
error checking:

```bash
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
```

That writes `build/<package>/compile_commands.json`. Point clangd, the VS Code
C/C++ extension, or CLion at it. It is gitignored, so everyone generates their
own.

The paths inside it are container paths such as `/home/ws/src/...`,
while your editor sees host paths such as `robot/ws/src/...`. If you want the
editor to resolve ROS headers correctly, run it against the container. In VS
Code that is the Dev Containers extension, command palette, "Attach to Running
Container", and pick `go2_robot`. This is optional and nothing depends on it.

### Naming conventions

We follow the ROS 2 style guide, not Google's. The two are close, since ROS 2
started from Google's and changed some things, but where they differ we follow
ROS 2. That is deliberate: `ament_uncrustify` enforces ROS 2 formatting and it
fails the build, so picking ROS 2 style means the written rule and the tool
agree instead of fighting.

| Thing | Style | Example |
|---|---|---|
| Files | `snake_case`, `.hpp` and `.cpp` | `frontier_explorer.cpp` |
| Types, classes, structs, enums | `CamelCase` | `FrontierExplorer` |
| Methods and functions | `snake_case` | `compute_next_goal()` |
| Variables | `snake_case` | `current_pose` |
| Member variables | `snake_case_` | `robot_state_` |
| Constants and macros | `CAPITALS_WITH_UNDERSCORES` | `MAX_LINEAR_VELOCITY` |
| Namespaces | `snake_case` | `namespace go2_self_exploration` |

Method naming is the main place the two differ: `compute_next_goal()`, not
`ComputeNextGoal()`. Types stay `CamelCase` in both. This also means ROS 2's own
source and the vendored CHAMP code follow the same convention we do, so you can
copy patterns from them directly.

Formatting rules the linter enforces, from the config shipped in our image:

- 2 spaces per indent level, never tabs
- 100 columns, not Google's 80
- the opening brace of a function, class or enum goes on its own line

ROS 2 names are always `snake_case`. That covers package names, node names,
topics, services, actions, parameters and message fields:

```
go2_self_exploration            package
frontier_explorer       node
/exploration/goal       topic
max_linear_velocity     parameter
```

Header guards use `#pragma once`. Include your own package's headers with
quotes and everything else with angle brackets.

### Running the linters and the tests

Both from inside the container. `colcon test` runs whatever each package wires
up, which today is the linters:

```bash
cd /home/ws
colcon build                  # test targets are created at build time
colcon test
colcon test-result --verbose  # colcon test only says pass or fail; this says why
```

Expect `36 tests, 0 errors, 0 failures`. To work on one package:

```bash
colcon test --packages-select go2_bringup
```

For faster feedback, run a linter on its own. These take a package directory and
need no build:

```bash
cd /home/ws/src
ament_flake8 go2_bringup --config ament_flake8.ini   # Python
ament_pep257 go2_bringup --add-ignore D213           # docstrings
ament_lint_cmake go2_bringup                         # CMakeLists.txt
ament_xmllint go2_bringup                            # package.xml
```

The two arguments are not optional. Without them you get 461 failures that are
not problems; see "What we lint, and the two exceptions" below.

Once a package holds C++, two more apply, and the first can fix its own findings:

```bash
ament_uncrustify src/go2_autonomy              # report
ament_uncrustify --reformat src/go2_autonomy   # rewrite in place
ament_cpplint src/go2_autonomy
```

`ament_uncrustify` exits non-zero with `No files found` on a package with no C++.
That is not a failure, and it is why the `CMakeLists.txt` blocks below do not
call it yet.

### What we lint, and the two exceptions

Every package of ours calls four linters explicitly instead of going through
`ament_lint_auto`. `ament_lint_auto` cannot pass an argument to a linter, and two
of ours need one:

```cmake
if(BUILD_TESTING)
  find_package(ament_cmake_flake8 REQUIRED)
  find_package(ament_cmake_lint_cmake REQUIRED)
  find_package(ament_cmake_pep257 REQUIRED)
  find_package(ament_cmake_xmllint REQUIRED)

  ament_flake8(CONFIG_FILE "${CMAKE_CURRENT_SOURCE_DIR}/../ament_flake8.ini")
  ament_pep257(--add-ignore D213)
  ament_lint_cmake()
  ament_xmllint()
endif()
```

with the matching `<test_depend>` entries in `package.xml`. Copy that block into
any package you create.

**`Q000`, in `src/ament_flake8.ini`.** ament enables flake8-quotes, which prefers
single quotes; this repository has used double quotes since before the linter
existed. Enforcing it would reformat every string in every launch file for no
behavioural gain — 461 failures, all of them that one rule. The file is a copy of
ament's own default with that single code added, so it stays the recognised
convention, not a house style.

**`D213`, passed to pep257.** `D212` and `D213` are mutually exclusive rules
about where a multi-line docstring summary starts. ament already ignores `D212`,
so ignoring `D213` as well would leave neither enforced. We keep the summary on
the first line, which is what `D212` describes.

```cpp
// Copyright 2026 INF3995-102
```

Without it you get three `No copyright message found` failures per file and a
red build, which is confusing when you never turned the copyright linter on.
Leave the `ament_cmake_copyright_FOUND` line alone; cpplint already covers it.

You do not have to fix formatting by hand. This rewrites the files in place:

```bash
ament_uncrustify --reformat src/go2_self_exploration
```

Run the linters on their own for fast feedback, rather than a full `colcon test`
cycle:

```bash
ament_uncrustify src/go2_self_exploration
ament_cpplint src/go2_self_exploration
```
Nothing else is suppressed. When the linter fails, it has found something.

None of these check naming. Uncrustify does whitespace, braces and line width;
cpplint does includes and header guards. Neither will flag a `CamelCase()`
method. Naming is enforced at code review.

Turning `ament_cpplint` on later commits you to copyright headers, because it
carries its own `legal/copyright` rule. Every `.hpp` and `.cpp` would then need a
first line like:

```cpp
// Copyright 2026 INF3995-102
```

Without it you get three `No copyright message found` failures per file and a red
build, which is confusing when you never enabled a copyright linter.

### Unit tests

There are none yet, and that is on purpose: no package of ours holds C++ so far.
`go2_bringup`, `go2_nav` and `go2_sim_world` are launch files, YAML and SDF, and
`go2_msgs` is message definitions. None of that is meaningfully unit testable, so
`colcon test` currently runs the linters and nothing else.

The first real target is the frontier explorer, which is deliberately designed as
a plain C++ class so it can be tested without a running ROS graph. R.Q.2 is
evaluated at the CDR, not the PDR, and it accepts a written manual procedure where
automated testing is unreasonable — locomotion being its own example. Most of the
robot side falls there; the algorithms do not.

gtest is not wired in by `ros2 pkg create`. A package that wants tests adds
`<test_depend>ament_cmake_gtest</test_depend>` to `package.xml` and this to the
`BUILD_TESTING` block:

```cmake
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_frontier_explorer test/test_frontier_explorer.cpp)
  target_link_libraries(test_frontier_explorer frontier_explorer)
```

The library target has to exist and be linked, otherwise the test cannot see
your class. That is what `target_link_libraries` above is for.

Then:

```bash
colcon test --packages-select go2_self_exploration
colcon test-result --verbose
```

`colcon test` only prints a pass or fail summary, which is why the second
command is always worth running: it shows what actually failed. It also runs the
linters alongside your gtest, so a package with passing tests still fails if the
formatting is off. Check which one failed before assuming your code is broken.

Write tests for anything with real logic, such as frontier selection or a
costmap query. Do not try to unit test node wiring: test the plain C++ classes
underneath and keep the node a thin wrapper around them. That is also why the
layout above separates `include/` from `src/`.

### Architecture diagrams

The architecture sections of the project report are drawn from the Mermaid
sources in `docs/architecture/`: `autonomie/` for the autonomy layer,
`simulation/` for the simulated environment, both styled by the shared
`mermaid.json`. Edit those, never the images. They describe the target
architecture, not the current state of each branch. To re-export at print
resolution, outside the repository:

```bash
cd robot/docs/architecture
OUT=~/architecture-png
for d in autonomie simulation; do
  mkdir -p "$OUT/$d"
  for f in "$d"/*.mmd; do
    npx -y -p @mermaid-js/mermaid-cli mmdc -i "$f" -o "$OUT/${f%.mmd}.png" \
      -c mermaid.json -b white -s 3
  done
done
```

## Making a map

### Why

SLAM builds an occupancy grid: a top-down picture of the environment where every
cell is free, occupied or unknown. Nav2's global planner needs one. Without a
map the robot can only react to what its lidar sees right now, and cannot plan a
route across a space larger than its own sensor range.

That splits the stack into two modes, and the difference is whether the robot
already knows the space:

| | `slam.launch.py` | `nav.launch.py` |
|---|---|---|
| Map | built live while you drive | loaded from a file |
| Does the robot know the space? | no, it is discovering it | yes, it localises inside it |
| Who publishes `map` to `odom` | slam_toolbox | AMCL |

Saving produces two files. The `.pgm` is the grid as a greyscale image, white
free, black occupied, grey unknown, and you can open it in any image viewer. The
`.yaml` holds the metadata that makes those pixels mean something: resolution in
metres per pixel, the origin, the free and occupied thresholds, and the path to
the `.pgm`. Commit both, so nobody has to redo the mapping run to use
navigation.

Worth being clear about why a human drives the robot here, when R.F.4 asks for
autonomous exploration. This is the development path, not the deliverable. You
need a map to test navigation against before the exploration node exists,
otherwise return-to-base and obstacle avoidance have nothing to run on. Later it
becomes the reference: map a world by hand, then check whether an autonomous run
produces something comparable.

### How slam_toolbox actually builds it

SLAM is a chicken-and-egg problem: you need a pose to place a measurement on a
map, and you need a map to work out a pose. Odometry alone will not do, because
it drifts. Ours drifts badly: the EKF counted 2.85 m over a stretch the robot
really walked 4.26 m, a 33% shortfall, because a trotting gait slips.

slam_toolbox solves both at once with two pieces.

**Scan matching**, which is the localisation half. Odometry gives a starting
guess, then the matcher tries poses around it and keeps the one that makes the
current scan line up best with what is already known. It is brute force over a
window, not gradient descent:

```yaml
correlation_search_space_dimension: 0.5     # a 0.5 m window, so +/- 0.25 m
correlation_search_space_resolution: 0.01   # 1 cm steps
```

That window is a hard limit worth understanding. If odometry is wrong by more
than 0.25 m between two processed scans, the correct answer is outside the search
and the match fails silently. With `minimum_travel_distance: 0.3` (of *odometry*,
so about 0.45 m of real travel) our 33% error accumulates about 0.15 m per
segment, leaving only 0.10 m of margin. That is why the map degrades on long fast
runs, and lowering `minimum_travel_distance` to 0.15 is the first lever to pull.

**A pose graph**, which is the mapping half. Every processed scan becomes a node
holding a pose and that scan; edges hold the measured movement between nodes plus
its uncertainty. A Ceres solver finds the set of poses that best satisfies every
edge at once.

The payoff is **loop closure**. Drive a lap and come back: odometry says you are
1.5 m from where you started, but the lidar sees the same place. slam_toolbox
adds an edge between the first and last node, re-runs the solver, and the error
is spread back over the whole lap instead of piling up at the end. In RViz you
see the walls jump and straighten. The thresholds are deliberately strict,
because a false loop closure folds the map in half and is unrecoverable:

```yaml
do_loop_closing: true
loop_search_maximum_distance: 3.0       # only look for loops within 3 m
loop_match_minimum_chain_size: 10       # ten consistent scans, not one
loop_match_minimum_response_fine: 0.45  # 45% agreement minimum
```

**The occupancy grid is a by-product**, rebuilt from the graph every
`map_update_interval` (2.0 s here, so `/map` publishes at 0.5 Hz). For each node,
every lidar ray is traced: cells along the way become free, the hit cell becomes
occupied, cells never crossed stay unknown. Two consequences we hit for real:

- an `inf` ray *clears* everything along its length, which is why the scan
  aliasing bug erased obstacles its neighbours had just marked;
- a bad scan stays in the graph, so its speckle reappears at every rebuild. It
  does not fade.

**Why `map` -> `odom` exists.** slam_toolbox never corrects odometry directly. It
lets `odom` -> `base_footprint` drift freely, because local controllers need that
edge smooth and continuous, and publishes the accumulated error as `map` ->
`odom`, which is free to jump on every loop closure. Measured at one instant:

| Transform | y | Published by |
|---|---|---|
| `odom` -> `base_footprint` | -2.85 m | the EKF, drifting |
| `map` -> `odom` | -1.32 m | slam_toolbox, the correction |
| `map` -> `base_footprint` | -4.15 m | the sum, the real pose |
| Gazebo ground truth | -4.26 m | |

This is also why the simulator's own static `map` -> `odom` publisher has to be
switched off: two publishers on one edge make the tree flicker.

**AMCL is the other half of the pair.** It is a particle filter, 500 to 2000 pose
hypotheses scored against a map it cannot build, so it needs one. That is exactly
why it refuses to publish `map` -> `odom` without an initial pose: with no
starting point the particles are scattered and their mean is meaningless.

### How

Start the mapping stack, drive around with teleop until the map in RViz looks
complete, then save it from another shell:

```bash
ros2 launch go2_bringup slam.launch.py
```

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

```bash
ros2 run nav2_map_server map_saver_cli -f src/go2_nav/maps/my_map
```

That writes `my_map.pgm` and `my_map.yaml`. Commit both, then rebuild `go2_nav`
so the new files are installed, and navigate on it:

```bash
colcon build --packages-select go2_nav
ros2 launch go2_bringup nav.launch.py map:=src/go2_nav/maps/my_map.yaml
```

`arena.yaml` is already committed, recorded on the default world, so you do not
have to do any of this to try navigation. Redo it when the world changes.

AMCL is seeded at the spawn pose by `set_initial_pose` in `nav2_params.yaml`, so
you can send a goal straight away. Use RViz's "2D Pose Estimate" only to correct
it, not to start it. See "Settings that navigation depends on, and why" for what
happens without that parameter.

**Two traps when saving.** The `colcon build` above is not optional:
`--symlink-install` links the files that existed when the package was last built,
so a map written afterwards sits in `src/` and is invisible to
`$(find-pkg-share go2_nav)`. Passing a path relative to `/home/ws`, as above,
works either way. And check the `image:` field in the saved `.yaml` is the bare
filename, not an absolute container path, or the map breaks on every other
machine.

### Looking at a saved map

```bash
eog robot/ws/src/go2_nav/maps/arena.pgm     # on the host, any viewer will do
```

White is free, black occupied, mid-grey unknown. Judging a map is a visual
comparison against the world it was recorded in, which is all R.F.8 asks for.
Two things to look for, both of which are normal:

- **Occlusion shadows.** Grey wedges trailing away from pillars and corners, on
  the far side from wherever the robot stood. No ray ever crossed them, so they
  stay unknown.
- **Unvisited regions.** `arena.pgm` as committed still has the south-west pocket
  and part of the north-east room unknown, because the run that produced it never
  went there. A map only fills in where the robot has actually been, which is the
  whole point of R.F.4.

## Rendering and performance

Gazebo Harmonic renders with `ogre2`, and it needs real OpenGL. On a machine
with working GPU drivers it is fine. In software it is slow, and the Gazebo
window often comes up black or stops responding, which is a rendering failure
rather than the simulation being broken.

`docker-compose.gpu.yml` passes `/dev/dri` through, adds the
container user to the host's `render` and `video` groups, and turns software
rendering off. The setup snippet enables it automatically by putting
`COMPOSE_FILE` in your `.env`, so `docker compose up -d` already picks it up.
It is tested on AMD and Intel integrated graphics. NVIDIA needs the NVIDIA
Container Toolkit on the host and a `gpus: all` entry, which is not set up here.

Mounting `/dev/dri` without the group ids is the trap. It looks like it should
work, GL falls back to `llvmpipe` anyway, and nothing in any log says so. The
`glxinfo` check from First time setup is the only way to tell.

Software rendering stays available as a fallback for machines with no usable
driver, for WSL, and for CI. Drop the `docker-compose.gpu.yml` entry from
`COMPOSE_FILE` in your `.env` and the base file forces `llvmpipe`. Pair it with
`gui:=false`, since the part that copes worst in software is the Gazebo window
itself, while the physics server and the sensors are fine headless.

Either way, expect a real time factor below 1.0. Judge whether something works
by looking at topic activity rather than by how smooth the animation is, and use
simulation time rather than the wall clock. The launch files start with the
RealSense D455 and the 4D Lidar L1 turned off for the same reason. The Velodyne
stays on because SLAM and Nav2 need it.

Navigation is the most sensitive to this. Nav2's timeouts assume something close
to real time, so a slow simulation can make the controller server report that it
failed to make progress when nothing is actually misconfigured.

## How the pieces fit together

Three couplings to know about before debugging anything. Two of them have
already caused real failures.

The transform tree is `map` to `odom` to `base_footprint` to `base_link`, or
`map` to `robot1/odom` and so on once a namespace is in play. `odom` to
`base_footprint` comes from two `robot_localization` EKF nodes started by
`robot.launch.py`. `map` to `odom` is owned by slam_toolbox while mapping and
by AMCL while navigating, so the simulator's own static publisher for that edge
has to be switched off. `slam.launch.py` and `nav.launch.py` do that by passing
`publish_map_odom_tf:=false`. If you write a launch file that starts the
simulator and a localiser yourself, do the same, or the tree will flicker
between two publishers and SLAM will look like it is drifting.

The Velodyne is a 3D lidar publishing `PointCloud2` on `/velodyne_points/points`,
but slam_toolbox and the Nav2 costmaps consume `LaserScan`.
`go2_nav/launch/scan_converter.launch.py` flattens one into the other on
`/scan`. Its height band in `config/pointcloud_to_laserscan.yaml` is the setting
most likely to need tuning: too low and the ground reads as a wall of obstacles,
too high and low obstacles are missed.

Velocity commands reach the robot as
`controller_server` to `/cmd_vel_nav` to `velocity_smoother` to
`/cmd_vel_smoothed` to `collision_monitor` to `/cmd_vel`, which CHAMP
subscribes to. Every link in that chain has to be configured or the robot sits
still while Nav2 reports a perfectly good plan. Under a namespace every one of
those is prefixed, `/robot1/cmd_vel` and so on, and the remap that feeds CHAMP
is relative for exactly that reason.

A mission algorithm that navigates sends goals to Nav2 rather than velocities
to `/cmd_vel`, so Nav2 stays the only thing driving the robot. The frontier
explorer works that way, and `node_controller` cancels its goals on stop.

## Vendored code

`src/unitree_go2_ros2/` is a copy of
https://github.com/khaledgabr77/unitree_go2_ros2 at commit
`55ff151632a0220bf3ae0c0772392615d86da7a8`. It provides the Go2 description, the
CHAMP controller and the Gazebo bringup. Treat it as read only.

We carry four local changes against it, each marked with an `INF3995-102 patch`
comment:

1. `unitree_go2_sim/package.xml` declared a dependency on `unitree_applications`,
   which is not a real package. Corrected to `unitree_application`. Without this
   `rosdep install` fails.
2. The static `map` to `odom` transform publisher in
   `unitree_go2_sim/launch/unitree_go2_launch.py` is now behind a
   `publish_map_odom_tf` argument, defaulting to true, so mapping and
   navigation can turn it off.
3. The same file declared a `gui` argument but never used it, so Gazebo always
   started its window and there was no way to run headless. The argument is now
   wired up, and `gui:=false` runs the physics server on its own.
4. Namespace plumbing, so more than one robot can exist at once. This one spans
   several files and is described under "Running more than one robot" below.
   In short: the description gained a `namespace` argument that prefixes every
   Gazebo topic and every `gz_frame_id`, and four parameter files moved to the
   `/**/` node-name wildcard so they still apply to a namespaced node.

Patches 2 and 3 are both in `unitree_go2_sim/launch/unitree_go2_launch.py`,
which we no longer launch: `go2_bringup` has its own `world.launch.py` and
`robot.launch.py`. The vendored file still works standalone and is worth keeping
as a reference, but those two patches can be dropped at the next vendor update
if nobody is using it.

If you update the vendored copy, reapply all four and update the commit above.

## Troubleshooting

| Problem | Fix |
|---|---|
| RViz or Gazebo cannot connect to the display | Run `xhost +local:` on the host, not in the container |
| Files in `ws/build` are owned by root | Create `robot/.env` as shown in setup, rebuild, then `sudo chown -R $USER:$USER ws` |
| `ros2: command not found` in a container shell | You are in a shell that skipped the setup scripts. Use `docker compose exec robot bash` |
| `/clock` publishes but `/joint_states`, `/imu/data` and `/odom` are silent | Two simulations running at once. `pgrep -c -f "gz sim"` should be 1. Run `docker compose restart robot` and relaunch. See "Ctrl-C does not always kill everything" |
| Robot ignores teleop, everything else looks correct | Same as above, or the robot has fallen over. Check body height: `ros2 topic echo /odom/ground_truth --once`. Roughly 0.30 is standing, 0.10 is on its side |
| Gazebo not responding, `create` repeats "Requesting list of world names" then times out | Gazebo transport discovery. Check `GZ_IP=127.0.0.1` is set: `docker compose exec robot env \| grep GZ_IP`. See the note below this table |
| Gazebo window is black | Software rendering. Check `docker compose exec robot glxinfo -B \| grep "OpenGL renderer"`. If it says `llvmpipe`, see Rendering and performance |
| `glxinfo` says `llvmpipe` even with the GPU override on | `RENDER_GID` in `.env` is wrong for this machine. Re-run the setup snippet, then `docker compose up -d --force-recreate` |
| Gazebo exits at once with a render engine error | Check `LIBGL_ALWAYS_SOFTWARE` is really set: `docker compose exec robot env \| grep -i gl` |
| Gazebo aborts with a Qt error and takes the sim down | No display reachable. Use `gui:=false` rather than unsetting `DISPLAY` |
| `MESA-LOADER` or `libEGL` warnings on stderr | Normal under software rendering, not the cause of a failure |
| Your new launch file or config is "not found" | Missing `install(DIRECTORY ...)` in that package's `CMakeLists.txt` |
| Builds for you, fails on a clean checkout | A dependency is missing from `package.xml` or `find_package` |
| Confusing CMake errors after a refactor | `rm -rf build install log` and rebuild |
| `colcon test` says failed but not why | Run `colcon test-result --verbose` |
| `ros2 control list_controllers` is empty or inactive | Gazebo started too slowly. Raise the `TimerAction` periods in `go2_bringup/launch/robot.launch.py`. Under a namespace, point the check at the right manager: `-c /robot1/controller_manager` |
| The robot collapses instead of standing | The effort controller did not activate. Same fix as above |
| Nav2 reports a valid path but the robot does not move | Something in the `cmd_vel` chain above is misconfigured. Check each topic with `ros2 topic hz` |
| `nav.launch.py` aborts with "Failed to bring up all requested nodes" and AMCL repeats "Please set the initial pose" | AMCL has no pose, so nothing publishes `map`->`odom` and the global costmap cannot activate. Confirm `set_initial_pose: true` is in the `amcl` section of `nav2_params.yaml` |
| Goal returns `error_code 208` (`NO_VALID_PATH`) from the middle of an open room | Isolated occupied cells in the SLAM map, each inflated into a 0.35 m disc. Check `min_height` in `pointcloud_to_laserscan.yaml` is 0.30, not 0.10 |
| Goal returns `error_code 205` (`START_OCCUPIED`) and repeats forever | The robot is in inflated space, or a recovery has just cleared the global costmap and the static layer has not repopulated it yet. Compare `/map` against `/global_costmap/costmap` at the robot's cell before blaming the planner |
| Robot reaches the goal position but the action never succeeds, then ignores every goal afterwards | The goal checker is still gating on heading. `yaw_goal_tolerance` must be >= pi |
| Robot falls over seconds after the first goal | It was driven before CHAMP had settled into a stable stand. Wait until `/odom/ground_truth` shows z ~0.24 and tilt under 5 degrees for a few seconds |
| Robot navigates for a while, then everything downstream goes strange at once | Check it is not on its back: `ros2 topic echo /odom/ground_truth --once`. Upside down, the Velodyne sees sky and floor, so `/scan`, the map and the planner all fail together and none of them is the cause |
| A freshly saved map is "not found" through `$(find-pkg-share go2_nav)` | `--symlink-install` only links files that existed at build time. Run `colcon build --packages-select go2_nav` |
| `pgrep -c -f "gz sim"` reports processes but nothing is running | Zombies left by a previous launch. `ps -eo pid,stat,comm` shows them as `Z`. Fixed by `init: true` in `docker-compose.yml`, which needs the container recreated to take effect |
| `docker compose stop` or `restart` says "permission denied" | Snap Docker's AppArmor profile went stale, usually after a kernel change. `sudo snap restart docker` reloads it and fixes it outright. See the note below the table |
| The container exits immediately with code 1 and no logs at all | Something in `entrypoint.sh` failed under `set -e`. A plain `var=$(failing command)` is enough: the assignment takes the substitution's exit status. Use the command as an `if` condition instead |
| An edit to `entrypoint.sh` or `ros_setup.sh` seems to have no effect | Both are `COPY`ed into the image, not bind-mounted. `docker compose up -d` reuses the existing image; you need `docker compose build` first |
| `worlds_generated/` is empty after starting the container | The workspace was not built when the entrypoint ran. Build it, then `ros2 run go2_sim_world generate_world.py`, or just pass `randomize:=true` at launch |
| A package stops configuring with `Could not find a package configuration file provided by "ament_cmake_flake8"` | The image lost a linter. They are installed by name in the Dockerfile precisely so this does not happen; rebuild the image; do not edit the CMakeLists |
| A node in a namespace behaves as if its parameter file were empty | A bare node-name key does not match a namespaced node. Check the file starts with `/**/`, and confirm with `ros2 param get /robot1/<node> <param>` |
| `/robot1/odom` is silent while `/robot1/odom/raw` publishes | The EKF got none of its parameters, so it has no inputs. Same wildcard cause as the row above |
| Two robots move together when only one is driven | The `cmd_vel` remap is absolute somewhere, so it stopped matching under the namespace. Check `ros2 topic echo /robot2/cmd_vel` while driving robot1 |
| Sensor data exists but nothing can transform it | `gz_frame_id` and `frame_prefix` disagree. Compare `ros2 topic echo /robot1/velodyne_points/points --once --field header` against `ros2 run tf2_tools view_frames` |
| Two robots, one sensor stream | A Gazebo topic in the xacro is missing its prefix. `gz topic -l` shows the real names; each robot must have its own |
| The second robot never spawns | Gazebo refuses a duplicate model name. `robot_name` follows the namespace, so give the two robots different namespaces |
| SLAM drifts, or the map flickers and jumps | Two publishers on `map` to `odom`. Confirm `publish_map_odom_tf:=false` reached the simulator |
| slam_toolbox never produces a map | Check `/scan` is publishing. If empty, the converter is not seeing `/velodyne_points/points` |
| `/scan` publishes but every range is `inf` | The height band in `pointcloud_to_laserscan.yaml` is wrong for your world |
| Advice online mentions `gzserver` or `libgazebo_ros_*.so` | That is Gazebo Classic. Look for Gazebo Harmonic or `gz sim` instead |

### A note on Gazebo transport

The failure above is worth understanding, because everything about it points
the wrong way. Gazebo transport finds peers over UDP multicast. Under
`network_mode: host` it picks a host interface, and if your loopback has no
`MULTICAST` flag, which is common, no process can find the simulation server.

What you see is a Gazebo window that never responds, `create` retrying
"Requesting list of world names" until it times out, `/clock` never ticking, and
`ros2 control list_controllers` reporting no controller manager. It looks like
Gazebo failed to start. It did not: the server runs fine, and its own log shows
the simulation running. It is simply invisible, and `gz topic -l` returns
nothing at all, which is the quickest way to confirm it.

`GZ_IP=127.0.0.1` in `docker-compose.yml` pins discovery to loopback. That is
correct here because every node runs inside the one container. If you ever split
nodes across containers or machines, this needs revisiting.

If the defaul render engine is slow, you can try ogre engine (work better on pc with no GPU)
`export GZ_SIM_RENDER_ENGINE=ogre` and launch the simulation `ros2 launch go2_bringup sim.launch.py`

### A note on snap Docker and "permission denied"

If Docker came from the snap, `docker compose stop`, `restart` and `down` can
start failing with:

```
Error response from daemon: Cannot restart container <id>: permission denied
```

Confusingly, `docker compose up -d` still works. The daemon is not allowed to
signal the container's processes, because the snap's AppArmor profile no longer
matches the running kernel. A kernel upgrade without a reboot, or a reboot into a
different kernel, is the usual trigger.

```bash
sudo snap restart docker
```

That reloads the profile and fixes it outright. It stops every container on the
machine, including the website stack, so do it when nothing is mid-run. If it
does not take, reload the profile directly:

```bash
sudo apparmor_parser -r /var/lib/snapd/apparmor/profiles/snap.docker.dockerd
```

Until you can run either, kill the processes inside the container instead. That
is as good as a restart for our purposes, because `init: true` in
`docker-compose.yml` makes PID 1 an init that reaps orphans:

```bash
docker compose exec robot bash -lc '
ps -eo pid=,stat=,comm= | while read pid stat comm; do
  [ "$pid" = "1" ] && continue
  case "$stat" in Z*) continue;; esac
  case "$comm" in bash|sh|ps|awk|grep|sed|sleep|read|while) continue;; esac
  kill -9 "$pid" 2>/dev/null
done'
```