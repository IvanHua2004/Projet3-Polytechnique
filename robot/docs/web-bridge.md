# Web dashboard bridge

The buttons on the website run missions here. The robot serves no HTTP and
knows nothing about the website: it runs **rosbridge**, which exposes its ROS
graph over a WebSocket on port 9090, and the website backend is a client of it
through **roslibpy**.

```
dashboard --POST /api/mission/start--> backend :5050
                                          |  roslibpy: call /go2_1/start_mission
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

node_controller --> /go2_1/robot_state --> rosbridge --> backend --"state_update"--> dashboard
                                                       roslibpy: subscribed to /go2_1/robot_state
```

A single robot is always `go2_1`, whichever launch started it. With
`exploration.launch.py`, which starts two robots by default, the second gets
the same interfaces under `go2_2` (`/go2_2/start_mission`, etc.). The backend's
default `ROBOT_IDS` is `go2_1,go2_2` to match; a robot that is listed but not
launched shows as "Hors ligne".

Every command gets an answer. The backend turns it into the HTTP status the
dashboard sees: 200 when the robot accepted, 409 with the reason when it
refused, 503 when rosbridge could not be reached.

`docker compose up` at the repository root starts all of it: the website, and
the simulation through `exploration.launch.py`, which brings up the map, Nav2
and rosbridge. The website lists `go2_1` and `go2_2` by default. For one robot,
change both together:

```bash
LAUNCH_ARGS="num_robots:=1" ROBOT_IDS=go2_1 docker compose up
```

To run the halves yourself, launch `exploration.launch.py` in the robot
container and run `docker compose up -d` in `website/`.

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

## The services

`node_controller` serves them, and they can be called without any website,
which is the quickest way to tell a robot problem from a backend one:

```bash
ros2 service call /go2_1/start_mission go2_msgs/srv/StartMission "{algorithm_id: frontier_exploration}"
ros2 service call /go2_1/stop_mission  go2_msgs/srv/StopMission  "{}"
ros2 service call /go2_1/identify      go2_msgs/srv/SelfIdentify "{}"
ros2 service call /go2_1/set_geofence  go2_msgs/srv/SetGeofence "{vertices: []}"
```

`set_geofence` is the state manager's, not `node_controller`'s: the safety
zone (R.F.19), described in [navigation.md](navigation.md#staying-inside-the-safety-zone-rf19).

They always live under `/{robot_id}/`, and so does `robot_state`, which is what
lets one rosbridge and one backend serve several robots. `robot_id` is the
robot's namespace, or `go2_1` when it has none, so a single robot has the same
ID with or without a namespace. In `sim.launch.py` without a
namespace, `cmd_vel`, `odom` and the algorithm stay at the root; in
`exploration.launch.py`, each of them follows the robot namespace.

| Launch | Mission interface | Driving |
|---|---|---|
| `sim.launch.py` | `/go2_1/start_mission`, `/go2_1/robot_state` | `/cmd_vel` |
| `sim.launch.py namespace:=go2_1` | `/go2_1/start_mission`, `/go2_1/robot_state` | `/go2_1/cmd_vel` |
| `exploration.launch.py num_robots:=2` | `/go2_1/start_mission`, `/go2_1/robot_state` (and `go2_2`) | `/go2_1/cmd_vel` (and `go2_2`) |

The backend addresses the robots listed in `ROBOT_IDS`
(`website/backend/constants/server.py`, or the `ROBOT_IDS` environment variable,
comma separated).

| Call | Answer |
|---|---|
| start, all fine | `success: true`, "Mission 'frontier_exploration' started", once launched |
| start, robot not ready | `success: false`, "The robot is not ready: its Nav2 is not active yet" |
| start, then stop before it launched | `success: false`, "Mission cancelled before the robot was ready" |
| start, unknown algorithm | `success: false`, with the ids it knows |
| start, another robot's id | `success: false`. An empty id means "whichever robot you are" |
| start, mission already running | `success: false` |
| start, robot identifying itself | `success: false` |
| stop | always `success: true`, saying whether a mission was running. Also ends an identify |
| identify, robot idle | `success: true`, "Identifying", at once |
| identify, mission starting or running | `success: false` |
| identify, already identifying | `success: false` |

`robot_state` says `NOT_READY` instead of `IDLE` until the robot can walk:
until its leg controller (`joint_group_effort_controller`) is active and, when
the launch runs Nav2 (`slam`, `nav` and `exploration`), until its Nav2 reports
itself active (`lifecycle_manager_navigation/is_active`). Nav2 is up some ten
seconds before the legs, and a mission started in between had a robot that
could not move. Nav2's action server alone is not enough either, as it is up a
few seconds before Nav2 takes goals; only a Nav2 whose lifecycle manager has
not come up within `nav2_service_grace` (60 s, a state manager parameter) is
taken as ready from it. The dashboard shows it as "Pas prêt" and keeps it
unselectable, and `start_mission` and `return_home` refuse it. A robot stuck
there had its Nav2 abort its own bringup, which leaves the servers up but
inactive, or its controller spawner fail: relaunch, as in
[troubleshooting.md](troubleshooting.md).

## Identify (R.F.1)

The dashboard's "Identifier" button makes the robot wiggle its body side to
side for 3 s, standing in place. `node_controller` publishes a body pose offset
on `body_pose` (relative, so it follows the namespace like `cmd_vel`) at 50 Hz,
which CHAMP's `quadruped_controller` turns into a roll of the trunk while the
feet stay planted. The roll fades in and out over the gesture
(`src/identify_gesture.cpp`), so the body never jerks, and ends on the neutral
pose. `robot_state` says `IDENTIFYING` meanwhile, then `IDLE`.

The robot never walks during it, so it needs neither Nav2 nor free space, and
cannot fall. That is also why it is refused during a mission: the algorithm and
Nav2 own the robot then, and the dashboard greys the button out anyway.

| Parameter | Default | |
|---|---|---|
| `identify_duration` | `3.0` | seconds |
| `identify_amplitude` | `0.25` | peak roll, radians (about 14°) |
| `identify_frequency` | `1.0` | wiggles per second |
| `identify_max_speedup` | `3.5` | see below |

The gesture is timed in wall time, so it lasts 3 s for whoever watches. In a
simulation running slower than real time that makes it faster for the robot,
and past a point the legs twitch without the body rolling. So it never
advances faster than `identify_max_speedup` times the simulation clock: at a
real-time factor above 1/3.5 it lasts its 3 s, below that it stretches.

### Not on the physical robot

This only works in simulation. `body_pose` is a CHAMP topic, and the physical
Go2 does not run CHAMP: its own firmware does the locomotion, through Unitree's
SDK. Nobody has checked yet which Go2 model the lab has, and that decides what
is possible:

- **Go2 EDU** exposes `unitree_sdk2` over DDS. Its `SportClient` has
  `Euler(roll, pitch, yaw)`, which is the same body wiggle as here, and canned
  gestures (`Hello()`, a paw wave, `Stretch()`, `Dance1()`, `Dance2()`). The
  dances last many seconds and cannot be interrupted cleanly, which fights
  R.F.2's stop in under a second, so prefer `Euler` or `Hello()`. `VuiClient`
  can also blink the head light (`SetBrightness`).
- **Go2 AIR/PRO** has no SDK access, only the WebRTC protocol of the mobile app,
  through the unofficial
  [`unitree_webrtc_connect`](https://github.com/legion1581/unitree_webrtc_connect).
- **Sound**: the Go2 has a speaker, but `unitree_sdk2` cannot play audio on it.
  Only the WebRTC audio channel can, which means a second connection stack next
  to DDS. Gazebo has no sound at all.

Whichever it is, the place to add it is `NodeController::play_identify`, behind
a parameter choosing the simulator or the robot. The service, the backend and
the dashboard stay as they are.

## Patrol (R.F.29)

The dashboard's "Patrouille" tool, on the map page, gives each robot an ordered
list of checkpoints, or loads them from the backend's `config/patrol.json`, and
starts them all at once. The state manager serves it, like the manual trajectory
it is built on:

```bash
ros2 service call /go2_1/start_patrol go2_msgs/srv/StartPatrol \
  "{checkpoints: [{x: 1.0, y: 1.5}, {x: -1.0, y: 1.5}, {x: -1.0, y: -1.5}]}"
ros2 topic echo /go2_1/trajectory_status --field message   # En route vers le point de contrôle 2 du tour 1
ros2 topic echo /go2_1/patrol_snapshot --no-arr             # one per checkpoint reached
ros2 service call /go2_1/stop_mission go2_msgs/srv/StopMission "{}"
```

The robot drives to each checkpoint through Nav2, `NAVIGATING` all along, and
after the last one starts over at the first, counting laps from 1. At each one
it stops, listens to its mono camera (`rgb_image`) for `patrol_dwell_seconds`
(3 s, clamped to at least the 2 s R.F.29 asks for, on the simulation's clock)
and publishes the last frame on `patrol_snapshot`, with the checkpoint, the lap
and the time. It goes on until `stop_mission`. A checkpoint it cannot reach is
skipped, so that an obstacle dropped on one does not end the patrol; once it has
given up on every checkpoint in a row, it stops with `trajectory_status`
`BLOCKED`. A fall, a low battery or an empty one end the patrol as they end a
trajectory.

A patrol does not map. While it runs, pauses included, the state manager keeps
slam_toolbox from taking new scans, and lets it again however the patrol ends:
`ros2 param get /go2_1/slam_toolbox paused_new_measurements` tells. The lidar
itself stays on, since the collision monitor stops a robot without it, and the
costmaps, the cliff guard and the odometry need it. Two consequences: nothing
corrects `map` to `odom` during a patrol, which relies on the lidar odometry
alone ([mapping.md](mapping.md#lidar-odometry)), and a checkpoint beyond the
edge of the robot's own map, which no longer grows, is skipped.

The camera bridge is lazy: Gazebo still renders the camera, but its frames,
raw 640 x 480 RGB ten times a second, are converted and sent only while the
state manager listens, during the pauses. `exploration.launch.py` keeps the
camera since it is needed here; `disable_camera:=true` leaves it out to spare
Gazebo, and the patrol then goes on with photos marked as missing.

## Adding an algorithm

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

## Why node_controller exists when rosbridge does

rosbridge exposes topics, services and actions; it cannot start or stop a
process. Launching an algorithm, holding it until the robot can walk, and
killing its process group on stop is what `node_controller` does, along with
the identify gesture. It runs during every mission, so it is C++ like the rest.

| File | Role |
|---|---|
| `include/go2_controller/algorithms.hpp` | which launch file each algorithm id starts |
| `src/algorithm_process.cpp` | starts `ros2 launch` in its own process group, stops it (SIGINT, then SIGKILL after `stop_grace_period`), tells when it exited |
| `src/identify_gesture.cpp` | the body pose of the identify wiggle at a given time |
| `src/node_controller.cpp` | the services, the relay from `algorithm_state` to `robot_state`, the wait for the joint controller and Nav2, halting the robot |
| `src/main.cpp` | takes SIGINT and SIGTERM itself, so the zero velocity still goes out on shutdown |

The child process only calls `setpgid` and `execvp` between `fork` and `exec`:
the node already runs DDS threads, and anything else there, a log line or an
allocation, can deadlock on a lock one of those threads held.

## What rosbridge lets through

Only what the backend uses: calls to `/*/start_mission`, `/*/stop_mission`,
`/*/identify`, `/*/return_home`, `/*/set_battery_threshold`, `/*/follow_trajectory`,
`/*/set_geofence`, `/*/start_patrol`, `/spawn_obstacle` and `/remove_obstacle`, subscriptions to
`/*/robot_state`, `/*/trajectory_status`, `/*/safety_alert`, `/*/patrol_snapshot`,
`/*/semantic_objects` and `/map`, and publishing to `/*/heartbeat`. Publishing on any other topic, calling any
other service and touching parameters are refused. This container listens on the
host's network interfaces, so without the filter anyone who can reach port 9090
could publish `/cmd_vel` and drive the robot.

The lists are the `services_glob`, `topics_sub_glob`, `topics_pub_glob` and
`params_glob` arguments of the rosbridge include in `sim.launch.py` and
`exploration.launch.py`. When a
backend feature needs a new topic or service, add it there, or rosbridge
refuses it and the backend reports the robot as not answering. An empty list
`""` means "allow everything", not nothing; `"[]"` is what refuses all.

## Communication loss and fallback behavior

To ensure safe and predictable operation, the autonomy layer (`go2_state_manager`) monitors two critical communication links:

1. **Ground Station ↔ Autonomy Layer**:
   - The web server backend broadcasts a periodic heartbeat on `/{robot_id}/heartbeat` (1 Hz) while alive.
   - If no heartbeat is received for `heartbeat_timeout_seconds` (default: 3.0 s) during an active mission (`EXPLORING`, `NAVIGATING`, or `STARTING`), the robot declares ground station communication loss.
   - It automatically and observably executes the configured `fallback_behavior` (default: `return_to_base`, or `safe_stop`):
     - **`return_to_base`**: halts current exploration, triggers `return_home()`, navigates back to base via Nav2 avoiding obstacles, and safely halts in `IDLE` upon arrival within tolerance. If return to base is aborted or cannot run, it immediately falls back to a safe stop.
     - **`safe_stop`**: immediately cancels all navigation goals, sends zero `cmd_vel` velocity, brings body posture to neutral, and transitions to `IDLE`.
   - When the web server is intentionally killed or stopped during an active mission, this fallback triggers automatically within 3 seconds.

2. **Autonomy Layer ↔ Robot Platform**:
   - Monitored via `/odom` timestamps. If odometry ceases for longer than `odom_timeout_seconds` (default: 2.0 s), the autonomy layer detects communication loss with the robot base.
   - Because navigation without odometry is unsafe, the robot unconditionally executes a safe stop (zero velocity, neutral pose) and transitions to `ERROR`. New missions are rejected until odometry is restored.

## When nothing happens

Work down the chain:

```bash
# 1. are rosbridge and the controller in the graph?
ros2 node list | grep -E "rosbridge|node_controller"

# 2. does the robot answer on its own, with no website involved?
ros2 service call /go2_1/stop_mission go2_msgs/srv/StopMission "{}"

# 3. did the backend reach rosbridge? Look for "Connected to the robot's
#    rosbridge". A 503 from the dashboard means it did not.
docker logs -f website-backend-1

# 4. is the algorithm actually driving?
ros2 action list                # /navigate_to_pose must be there
ros2 topic echo /cmd_vel        # non zero during a mission, 0.0 after
ros2 topic echo /algorithm_state  # what the algorithm says
ros2 topic echo /go2_1/robot_state  # what the backend gets, once a second: 1 EXPLORING, 0 IDLE
```
