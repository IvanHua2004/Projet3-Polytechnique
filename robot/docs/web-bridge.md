# Web dashboard bridge

The buttons and map tools on the website run missions and safety controls here.
The robot serves no HTTP and knows nothing about the website: it runs
**rosbridge**, which exposes a whitelisted slice of its ROS 2 graph over a
WebSocket on port 9090, and the website backend is a client of it through
**roslibpy** (`website/backend/robot_client.py`).

```text
dashboard --POST /api/mission/start--> backend :5050
                                          |  roslibpy: call /go2_1/start_mission
                                          v  (go2_msgs/srv/StartMission)
                                  rosbridge :9090
                                          |
                                          v
                                   node_controller (/go2_1/start_mission, stop_mission)
                                          |  mission_manager/start, stop
                                          v
                                 state_manager_node (/go2_1/identify, return_home,
                                   |      ^          set_battery_threshold,
              exploration/start,   |      |          follow_trajectory, set_geofence)
              exploration/stop     v      | /go2_1/exploration_status
                        frontier_explorer_node --goals--> Nav2 --> /go2_1/cmd_vel
                                                                     |
                                                                cliff_guard --> cmd_vel_safe

state_manager_node --state (2 Hz)--> node_controller (+ TF pose in map)
                                          --> /go2_1/robot_state --> rosbridge --> backend
state_manager_node --> /go2_1/trajectory_status, /go2_1/safety_alert --> rosbridge --> backend
cliff_guard        --> /go2_1/safety_alert                           --> rosbridge --> backend
map_merger         --> /map (merged OccupancyGrid)                   --> rosbridge --> backend
```

A single robot is always `go2_1`, whichever launch started it. With
`exploration.launch.py`, which starts two robots by default, the second gets
the same interfaces under `go2_2` (`/go2_2/start_mission`, etc.). The backend's
default `ROBOT_IDS` is `go2_1,go2_2` to match; a robot that is listed but not
launched shows as "Hors ligne" (`OFFLINE`).

Every command gets an answer. The backend turns it into the HTTP status the
dashboard sees: `200` when accepted, `409` with the French reason when refused,
`503` when rosbridge or the robot could not be reached.

`docker compose up` at the repository root starts all of it: the website
(`frontend`, `backend`, `ollama`), and the simulation through
`exploration.launch.py`, which brings up the robots, SLAM, Nav2, `map_merger`
and rosbridge. For one robot, change `LAUNCH_ARGS` and `ROBOT_IDS` together:

```bash
LAUNCH_ARGS="num_robots:=1" ROBOT_IDS=go2_1 docker compose up
```

To run the halves yourself, launch `exploration.launch.py` in the robot
container and run `docker compose up -d` in `website/`.

Then open <http://localhost:8080>, pick the robots on **Robot Stats** (or issue
a command in the natural-language bar), and press **Lancer la mission**. The Go2
cards turn **En exploration** (`EXPLORING`) while the merged map grows live on
the **Cartes** page and in RViz; **Terminer la mission** stops them in under a
second, and **Retour à la base** sends the fleet back to their start poses.

The backend looks for rosbridge at `host.docker.internal:9090`, which
`website/docker-compose.yml` maps to the host gateway (because the `robot`
container runs with `network_mode: host`). A robot on another machine on the
network is configured via `ROSBRIDGE_HOST=192.168.1.20` on the backend, and
`rosbridge_port:=` changes the port on the robot side.

Turn the bridge off when you want `/cmd_vel` to yourself, for teleop or for an
isolated measurement:

```bash
ros2 launch go2_bringup sim.launch.py web_bridge:=false
```

## The services

All robot-facing services can be called directly from a container shell without
any website, which is the quickest way to separate a robot issue from a backend
one:

```bash
ros2 service call /go2_1/start_mission         go2_msgs/srv/StartMission        "{algorithm_id: frontier_exploration}"
ros2 service call /go2_1/stop_mission          go2_msgs/srv/StopMission         "{}"
ros2 service call /go2_1/identify              go2_msgs/srv/SelfIdentify        "{}"
ros2 service call /go2_1/return_home           go2_msgs/srv/ReturnHome          "{}"
ros2 service call /go2_1/set_battery_threshold go2_msgs/srv/SetBatteryThreshold "{threshold: 30.0}"
ros2 service call /go2_1/follow_trajectory     go2_msgs/srv/FollowTrajectory    "{waypoints: [{x: 2.0, y: 0.0, z: 0.0}]}"
ros2 service call /go2_1/set_geofence          go2_msgs/srv/SetGeofence         "{vertices: []}"
```

Simulation-only obstacle services (served globally by `obstacle_bridge` in
`go2_sim_tools`):

```bash
ros2 service call /spawn_obstacle  go2_msgs/srv/SpawnObstacle  "{at_position: true, x: 2.0, y: 1.0}"
ros2 service call /remove_obstacle go2_msgs/srv/RemoveObstacle "{}"
```

Per-robot services and topics always live under `/{robot_id}/`, so one
rosbridge and one backend serve the entire fleet. `robot_id` is the robot's
namespace, or `go2_1` when it has none.

| Launch | Web bridge interface | Driving |
|---|---|---|
| `sim.launch.py` | `/go2_1/start_mission`, `/go2_1/robot_state`, … | `/cmd_vel` |
| `sim.launch.py namespace:=go2_1` | `/go2_1/start_mission`, `/go2_1/robot_state`, … | `/go2_1/cmd_vel` |
| `exploration.launch.py num_robots:=2` | `/go2_1/*` and `/go2_2/*`, plus shared `/map` | `/go2_1/cmd_vel` and `/go2_2/cmd_vel` |

When the launch runs Nav2 (`slam`, `nav` and `exploration`), `state_manager_node`
reports `NOT_READY` instead of `IDLE` until that robot's Nav2 stack is active
(`lifecycle_manager_navigation/is_active` or a ready `navigate_to_pose` action
server). The dashboard shows it as **Pas prêt** and keeps mission/RTH buttons
disabled until bringup finishes.

## How `state_manager` and `node_controller` divide the work

Every robot runs both `state_manager_node` (`go2_state_manager`, started by
`robot.launch.py`) and, when `web_bridge:=true`, `node_controller`
(`go2_controller`):

| Node | Role |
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
unselectable, and `start_mission` and `return_home` refuse it. Nav2 cannot come
up without its map, and SLAM's own bringup can stop halfway on a loaded machine:
a `slam_toolbox` still unconfigured or inactive after `slam_stuck_delay` (20 s)
is configured or activated by the state manager. A robot stuck
there had its Nav2 abort its own bringup, which leaves the servers up but
inactive, or its controller spawner fail: relaunch, as in
[troubleshooting.md](troubleshooting.md).

## Debug log (R.C.1)

Every second, `state_manager_node` logs one line at `INFO` with what it
publishes on `robot_state` and what only the robot knows (`src/status_line.cpp`,
throttled to `STATUS_LOG_THROTTLE_MS` on the node's clock):

```text
[go2_1] EXPLORING | battery 87.3 % (returns at 30.0 %) | odom x=1.23 y=-0.46 yaw=1.57 rad | travelled 12.35 m | home 4.20 m | slope FLAT | ground station OK
```

The pose is the odometry's: `node_controller` turns it into the map frame for
the backend. `waypoint i/n` appears during a manual trajectory or a patrol, and
`reason:` in `ERROR`. State transitions are logged by name too
(`State transition: EXPLORING -> IDLE`). The backend keeps its own 1 Hz log, in
the map frame, saved with each mission: see `website/docs/api-contract.md`.

## Identify (R.F.1)

The dashboard's **Identifier** button makes the robot wiggle its body side to
side for 3 s while standing in place. `state_manager_node`
(`src/identify_gesture_player.cpp` and `src/identify_gesture.cpp`) publishes a smooth roll offset on `body_pose` at
50 Hz (`IDENTIFY_FRAME_PERIOD = 20 ms`), which CHAMP's `quadruped_controller`
turns into a trunk roll while all four feet stay planted. The roll fades in and
out smoothly so the body never jerks, and finishes on the neutral pose.
`robot_state` reports `IDENTIFYING` meanwhile, then returns to `IDLE`.

| Parameter (`state_manager`) | Default | Meaning |
|---|---|---|
| `identify_duration` | `3.0` | Gesture duration in seconds |
| `identify_amplitude` | `0.25` | Peak roll in radians (about 14°) |
| `identify_frequency` | `1.0` | Oscillations per second |

### Physical robot notes

`body_pose` is a CHAMP topic, and the physical Go2 runs Unitree's onboard
locomotion firmware rather than CHAMP:

- **Go2 EDU** exposes `unitree_sdk2` over DDS (`SportClient::Euler(roll, pitch, yaw)`
  or `Hello()`, plus `VuiClient::SetBrightness` for the head LED). Avoid multi-second
  canned dances that cannot be interrupted within R.F.2's 1 s stop bound.
- **Go2 AIR/PRO** only exposes the mobile app's WebRTC protocol.

When wiring physical hardware, add the SDK call behind a platform parameter in
`IdentifyGesturePlayer::play` (`go2_state_manager/src/identify_gesture_player.cpp`); the ROS
service, backend and Angular UI stay unchanged.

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

## Adding a mission behavior

Mission behaviors run as ROS 2 nodes in the robot's namespace and expose a pair
of start/stop services (`go2_msgs/srv/StartExploration` and
`go2_msgs/srv/StopExploration`). `state_manager_node` maps `algorithm_id` names
to those service pairs in
`go2_state_manager/include/go2_state_manager/constants.hpp`:

```cpp
inline const std::map<std::string, BehaviorDefinition> BEHAVIORS = {
  {"frontier_exploration", {"exploration/start", "exploration/stop"}},
  {"my_behavior", {"my_behavior/start", "my_behavior/stop"}},
};
```

To add a behavior:
1. Create your node so it stays idle until its `<name>/start` service is called,
   cancels any Nav2 goals and halts cleanly when `<name>/stop` is called, and
   publishes `go2_msgs/msg/ExplorationStatus` (`RUNNING`, `SUCCEEDED`,
   `CANCELED`, `FAILED`) on `exploration_status`.
2. Launch the node inside `robot.launch.py` (or your dedicated bringup launch)
   under the robot's namespace.
3. Register its service pair in `BEHAVIORS` above and pass its `algorithm_id` in
   `StartMission` (default `DEFAULT_ALGORITHM_ID = "frontier_exploration"` in
   `website/backend/constants/mission.py`).

## What rosbridge lets through

Only what the backend uses (`sim.launch.py` and `exploration.launch.py`):

- **Services (`services_glob`):** `/*/start_mission`, `/*/stop_mission`,
  `/*/identify`, `/*/return_home`, `/*/set_battery_threshold`,
  `/*/follow_trajectory`, `/*/set_geofence`, `/*/start_patrol`,
  `/spawn_obstacle`, `/remove_obstacle`, and `/reset_simulation`
  (`exploration.launch.py` only)
- **Subscribed topics (`topics_sub_glob`):** `/*/robot_state`,
  `/*/trajectory_status`, `/*/safety_alert`, `/*/patrol_snapshot`,
  `/*/semantic_objects`, `/map`
- **Published topics (`topics_pub_glob`):** `/*/heartbeat`
- **Parameters (`params_glob`):** `'[]'` (all refused)

Because the `robot` container shares the host's network stack, locking down
`rosbridge` prevents anyone on port 9090 from publishing directly to `/cmd_vel`
or mutating node parameters. When a new backend feature needs another service or
topic, add it to the relevant allowlist in both `sim.launch.py` and
`exploration.launch.py`. Note that `""` means "allow everything" in rosbridge,
whereas `"'[]'"` refuses all.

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
   - Monitored via `odom/raw` and `imu/data`. If either stops for longer than `odom_timeout_seconds` (default: 2.0 s), the autonomy layer detects communication loss with the robot base.
   - The timeout is measured on the node clock, which is the simulation time in Gazebo (`use_sim_time`) and the system time on the real robot. A simulator that stalls under load freezes its clock along with its sensors, so it is not mistaken for a lost robot.
   - Because navigation without odometry is unsafe, the robot unconditionally executes a safe stop (zero velocity, neutral pose) and transitions to `ERROR`. New missions are rejected until odometry is restored.

## When nothing happens

Work down the chain inside the robot container:

```bash
# 1. Are rosbridge, node_controller, state_manager, and the explorer in the graph?
ros2 node list | grep -E "rosbridge|node_controller|state_manager|frontier_explorer"

# 2. Does the robot answer on its own, with no website involved?
ros2 service call /go2_1/stop_mission go2_msgs/srv/StopMission "{}"

# 3. Did the backend reach rosbridge? Look for "Connected to the robots' rosbridge".
#    (Run from the host.)
docker compose logs backend | tail -n 30

# 4. Inspect live state, exploration status, and velocity commands:
ros2 action list | grep navigate_to_pose
ros2 topic echo /go2_1/robot_state --once
ros2 topic echo /go2_1/exploration_status --once
ros2 topic echo /go2_1/cmd_vel --once
```
