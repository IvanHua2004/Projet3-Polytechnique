# API Contract

Interfaces between:
- **Frontend ↔ Backend** — Angular operator dashboard (`:8080`, proxied via Nginx or Angular dev proxy) consuming REST endpoints and Socket.IO streams on `:5050`.
- **Backend ↔ Ollama** — local LLM server (`http://ollama:11434`, model `qwen2.5:3b`) translating natural-language operator commands (R.F.21).
- **Backend ↔ Robot** — the robots' ROS 2 services and topics, reached over WebSocket through a single whitelisted `rosbridge_server` on port `9090` (`website/backend/robot_client.py` via `roslibpy`).

Base URL (HTTP REST): `http://<backend-host>:5050`  
Base URL (Socket.IO, frontend ↔ backend): `ws://<backend-host>:5050/socket.io/`  
Base URL (rosbridge, backend ↔ robot): `ws://<robot-host>:9090`

All request and response bodies are JSON unless noted (such as binary image/map exports). User-facing `message` strings are in French; internal ROS node logs stay in English.

---

## Conventions

### `RobotState`

The names and numbers of `go2_msgs/msg/RobotState`. Each robot publishes the numeric constant, `robot_client.py` (`STATE_NAMES`) converts it to the string name, and the string name is what the frontend receives.

| `go2_msgs` | Name | Meaning |
|---|---|---|
| `0` | `IDLE` | Ready, standing idle, no mission running |
| `1` | `EXPLORING` | Autonomous frontier exploration in progress (R.F.4) |
| `2` | `RETURNING` | Navigating back to its start/home position (R.F.6, R.F.7, or comm-loss fallback) |
| `3` | `ERROR` | Fault reported by the robot (e.g. IMU fall, odometry timeout, or failed RTH), carrying a `reason` |
| `4` | `IDENTIFYING` | Executing the 3 s trunk-roll identify gesture (R.F.1) |
| `5` | `STARTING` | Mission start requested, waiting for the behavior service to confirm |
| `6` | `NOT_READY` | Connected, but leg controllers or Nav2 are still activating at startup; transitions to `IDLE` automatically |
| `7` | `NAVIGATING` | Following a manual waypoint trajectory (R.F.13), a selected A* path (R.F.14), a patrol loop (R.F.29), or walking into a newly applied safety zone |
| — | `OFFLINE` | Backend-only state: no `robot_state` received for `OFFLINE_TIMEOUT_SEC` (3 s), or none received yet |

### `Slope` (R.F.28)

Reported in `go2_msgs/msg/RobotState.slope` and converted by `constants/slope.py`:

| `go2_msgs` | Name | Meaning |
|---|---|---|
| `0` | `FLAT` | Robot standing or moving on level ground ($< 2^\circ$ tilt) |
| `1` | `UP` | Robot climbing a slope ($> 4^\circ$ rise along direction of travel) |
| `2` | `DOWN` | Robot descending a slope ($> 4^\circ$ drop along direction of travel) |

### `Point`

Coordinates are expressed in metres in the shared `map` frame:

```json
{ "x": 0.0, "y": 0.0 }
```

---

## HTTP Routes (Frontend ↔ Backend)

### Robots & Trajectories (R.F.1, R.F.3, R.F.13, R.F.14)

| Method | Path | Description |
|---|---|---|
| `GET` | `/api/robots` | List configured robots (`ROBOT_IDS`) with their latest `state`, `battery`, `distanceToHome`, and `reason` |
| `POST` | `/api/robots/:id/identify` | Trigger a 3 s visible trunk-roll identify reaction (`200`, `409`, `503`) (R.F.1) |
| `POST` | `/api/robots/:id/trajectory` | Send 1 to 50 waypoints to follow in order (`WAYPOINTS` for R.F.13, or `DESTINATION` for R.F.14) |
| `DELETE` | `/api/robots/:id/trajectory` | Cancel that robot's active trajectory, or clear a `BLOCKED` trajectory alert |
| `GET` | `/api/robots/:id/paths?x=&y=` | Compute 3 distinct candidate A* paths from the robot's current pose to `(x, y)` (R.F.14) |

```jsonc
// GET /api/robots — battery is null until the robot's first robot_state message
// → 200
{
  "robots": [
    { "id": "go2_1", "state": "IDLE", "battery": 87.5, "distanceToHome": 0.12, "reason": "" }
  ]
}

// POST /api/robots/go2_1/identify
// 200 accepted, 409 refused (unknown robot, mission running, already identifying), 503 unreachable.
// → 200 { "id": "go2_1", "accepted": true, "message": "Identification lancée" }

// POST /api/robots/go2_1/trajectory
// 1 to 50 waypoints in the map frame. mode is "WAYPOINTS" (default) or "DESTINATION".
// 200 accepted, 400 invalid schema, 409 refused (not IDLE, outside geofence, Nav2 not ready), 503 unreachable.
{ "waypoints": [{ "x": 1.0, "y": 2.0 }, { "x": 3.5, "y": -1.2 }], "mode": "WAYPOINTS" }
// → 200 { "id": "go2_1", "accepted": true, "message": "Trajectoire de 2 point(s) lancée" }

// GET /api/robots/go2_1/paths?x=4.0&y=2.0
// Runs A* on the latest merged OccupancyGrid (/map), avoiding walls, dynamic obstacles, other robots,
// and staying inside the active geofence (at least 0.35 m from its border).
// 200 with 3 candidate paths, 400 non-numeric x/y, 409 no map / unknown pose / unreachable / outside geofence.
// → 200
{
  "id": "go2_1",
  "destination": { "x": 4.0, "y": 2.0 },
  "paths": [
    { "id": "path-1", "length": 4.25, "waypoints": [{ "x": 1.4, "y": 0.7 }, { "x": 4.0, "y": 2.0 }] },
    { "id": "path-2", "length": 5.10, "waypoints": [{ "x": 1.1, "y": 1.8 }, { "x": 4.0, "y": 2.0 }] },
    { "id": "path-3", "length": 5.60, "waypoints": [{ "x": 2.5, "y": -0.4 }, { "x": 4.0, "y": 2.0 }] }
  ]
}
```

### Fleet Mission Control, History & Map Exports (R.F.2, R.F.4, R.F.6, R.F.12, R.F.16, R.F.17, R.C.1)

| Method | Path | Description |
|---|---|---|
| `POST` | `/api/mission/start` | Start autonomous exploration on `{ robots }` (empty/omitted = all `ROBOT_IDS`), clear live semantic markers, and open a `missions.json` record (R.F.2, R.F.4) |
| `POST` | `/api/mission/stop` | Stop the active mission in $< 1\text{ s}$ on `{ robots }` (skips robots on a manual trajectory) and cancel any running NL plan (R.F.2) |
| `POST` | `/api/missions/return-to-base` | *(Aliases: `/api/mission/return-to-base`, `/api/mission/return_home`)* Remove the fleet safety zone and command every non-returning robot back to its start pose (R.F.6) |
| `GET` | `/api/missions` | List recorded missions with `?limit=&page=&sort=&order=` (`sort`: `date`\|`duration`\|`robots`\|`distance`, `order`: `desc`\|`asc`) (R.F.12) |
| `GET` | `/api/missions/:id/logs` | Fetch full mission details, per-robot distances, recorded semantic objects, and chronological debug event log on demand (R.C.1) |
| `GET` | `/api/missions/:id/map` | Fetch the saved occupancy map PNG (`data:image/png;base64,...`) and metadata for replay (R.F.8, R.F.17) |
| `GET` | `/api/missions/:id/map/png` | Download saved map as `image/png` with overlaid semantic objects and placed obstacles |
| `GET` | `/api/missions/:id/map/jpg` | Download saved map as `image/jpeg` with overlaid semantic objects and placed obstacles |
| `GET` | `/api/missions/:id/map/pgm` | Download saved map as ROS 2 `image/x-portable-graymap` (`P5` PGM) |
| `GET` | `/api/missions/:id/map/yaml` | Download saved map metadata as ROS 2 `application/yaml` referencing `mission_<id>.pgm` |
| `GET` | `/api/missions/:id/snapshots` | List photos captured during a patrol mission (`robot`, `checkpoint`, `lap`, `at`, `position`, `image`) (R.F.29) |
| `GET` | `/api/missions/:id/snapshots/:snapshotId/image` | Serve a single patrol checkpoint photo as `image/jpeg` (R.F.29) |
| `GET` | `/api/missions/analysis` | Comparative metrics across completed missions, oldest first, for the **Analyses** page (R.F.16) |
| `DELETE` | `/api/missions/:id` | Delete one finished mission (`200 { id, message }`, `404` unknown, `409` still running) |
| `DELETE` | `/api/missions` | Delete all finished missions, or only `?ids=1,2,3` (`400` if `ids` is malformed/empty; running missions are preserved) |

> **Note on legacy contract stubs:** `/api/robots/:id/goto`, `/api/missions/start`, `/api/missions/end`, `/api/missions/save`, and `GET /api/missions/:id` remain in `api_routes.py` only as unimplemented `418` placeholders from the initial draft contract; the dashboard uses `/api/mission/start`, `/api/mission/stop`, `/api/robots/:id/trajectory`, and `GET /api/missions/:id/logs`, and missions are persisted automatically by `mission_logger.py`.

```jsonc
// POST /api/mission/start  (body optional: { "robots": ["go2_1", "go2_2"] })
// 200 if at least one robot accepted, 409 if a mission is already running or all refused, 503 if all unreachable.
// → 200
{
  "status": "moving",
  "robots": ["go2_1", "go2_2"],
  "algorithmId": "frontier_exploration",
  "missionId": 4,
  "results": {
    "go2_1": { "accepted": true, "message": "Mission transmise au gestionnaire d'états" },
    "go2_2": { "accepted": true, "message": "Mission transmise au gestionnaire d'états" }
  }
}

// GET /api/missions?limit=10&page=1&sort=date&order=desc
// status: "starting" | "inProgress" | "finished" | "failed" | "interrupted"
// kind: "EXPLORATION" | "PATROL"
// → 200
{
  "missions": [
    {
      "id": 3,
      "startedAt": "2026-10-30T18:02:11+00:00",
      "kind": "EXPLORATION",
      "eventCount": 6,
      "distance": 19.85,
      "duration": 125,
      "robots": ["go2_1", "go2_2"],
      "status": "finished"
    }
  ],
  "total": 37
}

// GET /api/missions/3/logs
// → 200
{
  "id": 3,
  "startedAt": "2026-10-30T18:02:11+00:00",
  "kind": "EXPLORATION",
  "events": [{ "robot": "go2_1", "event": "EXPLORING", "at": "2026-10-30T18:02:15+00:00" }],
  "distances": { "go2_1": 12.35, "go2_2": 7.5 },
  "semanticObjects": [],
  "duration": 125,
  "robots": ["go2_1", "go2_2"],
  "status": "finished"
}

// GET /api/missions/analysis
// → 200
{
  "missions": [
    {
      "id": 3,
      "startedAt": "2026-10-30T18:02:11+00:00",
      "durationSec": 760.0,
      "robots": ["go2_1", "go2_2"],
      "exploredAreaM2": 118.48,
      "distanceM": 328.76,
      "batteryUsed": 15.3,
      "batteryCurve": [{ "distance": 0.0, "battery": 98.0 }]
    }
  ]
}
```

### Autonomous Patrol (R.F.29)

Each robot walks its ordered list of 2 to 50 checkpoints in the shared `map` frame and loops back to the first checkpoint until stopped. At each checkpoint it pauses for `patrol_dwell_seconds` ($3\text{ s}$, clamped to $\ge 2\text{ s}$) and captures a photo with its RGB camera while SLAM measurement updates stay paused (`paused_new_measurements = true`). Photos are stored under `data/snapshots/<missionId>/<snapshotId>.jpg`.

| Method | Path | Description |
|---|---|---|
| `GET` | `/api/patrol` | Return the running patrol (or the most recent one) with its checkpoints and snapshots (`null` before any patrol) |
| `GET` | `/api/patrol/checkpoints` | Load preset checkpoints from `config/patrol.json` (`PATROL_CONFIG_PATH`) filtered to `ROBOT_IDS` (`404` missing, `500` invalid) |
| `POST` | `/api/patrol/start` | Validate checkpoints lie on explored cells, then start a `PATROL` mission (`200`, `400`, `409`, `503`) |
| `POST` | `/api/patrol/stop` | Stop `{ robots }` (or all robots of the running patrol when omitted; `409` when no patrol is running) |

```jsonc
// POST /api/patrol/start
{
  "robots": {
    "go2_1": [{ "x": 1.0, "y": 1.5 }, { "x": -1.0, "y": 1.5 }],
    "go2_2": [{ "x": 3.5, "y": 1.5 }, { "x": 5.5, "y": 1.5 }, { "x": 5.5, "y": -1.5 }]
  }
}
// → 200
{
  "status": "moving",
  "robots": ["go2_1", "go2_2"],
  "missionId": 7,
  "results": {
    "go2_1": { "accepted": true, "message": "Patrouille de 2 point(s) de contrôle" },
    "go2_2": { "accepted": true, "message": "Patrouille de 3 point(s) de contrôle" }
  }
}
```

### Safety Zone / Geofence (R.F.19)

One rectangular zone for the whole fleet in the `map` frame (each side $\ge 1.5\text{ m}$, area $\ge 4\text{ m}^2$). Stored in `data/geofence.json`, validated atomically across all online robots (`validate_only=true`) before being applied, and automatically re-sent to robots coming back online. Any manual or automatic return-to-base removes the zone (R.F.6, R.F.7), and `PUT` returns `409` while any robot is `RETURNING`.

| Method | Path | Description |
|---|---|---|
| `GET` | `/api/geofence` | Current fleet safety zone → `{ zone }` (`null` when none) |
| `PUT` | `/api/geofence` | Validate on every robot first, then apply to the fleet (`200`, `400`, `409`, `503`) |
| `DELETE` | `/api/geofence` | Remove the safety zone from every robot → `200 { zone: null, message, results }` |

### Dynamic Obstacles & Simulated Models (R.F.18)

Forwards primitive obstacle or `go2_sim_world` semantic/distractor model placement and removal to `obstacle_bridge` (`/spawn_obstacle`, `/remove_obstacle`).

| Method | Path | Description |
|---|---|---|
| `GET` | `/api/obstacles` | List obstacles/models added from the dashboard → `{ obstacles: [...] }` |
| `POST` | `/api/obstacles` | Spawn a static `box`/`cylinder` or named Gazebo `model` (`200`, `400`, `409`, `503`) |
| `DELETE` | `/api/obstacles/:name` | Remove a named obstacle (`200`, `409`, `503`) |
| `DELETE` | `/api/obstacles` | Remove every obstacle managed by `obstacle_bridge` |

```jsonc
// POST /api/obstacles — primitive obstacle
{ "shape": "box", "color": "#e6661a", "size": 0.5, "height": 1.0, "x": 2.0, "y": -1.5, "force": false }
// POST /api/obstacles — Gazebo model from go2_sim_world/models
{ "model": "fire_extinguisher", "x": 2.0, "y": -1.5, "force": false }
```

### Semantic Objects & Safety Alerts

| Method | Path | Description |
|---|---|---|
| `GET` | `/api/semantic-objects` | List deduplicated semantic objects (`hazard`, `pillar`, `crate`) detected by the fleet → `{ objects: [...] }` |
| `GET` | `/api/alerts?limit=` | Most recent safety alerts (`CLIFF`, `SENSOR_SILENT`, `FALLEN`) first → `{ alerts: [...], total }` (`400` if `limit` $< 1$) |

### Natural-Language Commands (R.F.21) & Battery Configuration (R.F.7)

| Method | Path | Description |
|---|---|---|
| `POST` | `/api/command/interpret` | `{ text }` (1–300 chars) → `200 { understood, summary, steps }`, `400` invalid text, `503` Ollama unavailable |
| `POST` | `/api/command/execute` | `{ steps }` re-validated by `CommandPlanSchema` → `202 { status: "running", steps: N }`, `400` bad schema, `409` another plan running |
| `GET` | `/api/config/battery-threshold` | Current low-battery auto-RTH threshold → `{ threshold }` (default `30.0`) |
| `PUT` | `/api/config/battery-threshold` | `{ threshold, robots? }` (`0`–`100`) → updates backend and calls `/{id}/set_battery_threshold` on the fleet |

---

## Socket.IO Events (Backend → Frontend)

All real-time streams share a single Socket.IO connection on port `5050` (`website/backend/socket_events.py` ↔ `website/frontend/src/app/services/robot-socket.service.ts`). On `(re)connect`, the backend immediately emits the current `state_update`, `battery_update`, `map_update` (if available), `obstacles_update`, `semantic_objects_update`, active `trajectory_update`s, `geofence_update`, and `slope_update`.

| Event (`SocketEvent`) | Payload | Trigger / Rate |
|---|---|---|
| `state_update` | `{ id, state, reason? }` | On state transition and on connect; `reason` included when `state === "ERROR"` |
| `battery_update` | `{ id, battery }` | Whenever battery changes by $\ge 0.1\,\%$, `null` when `OFFLINE`, and on connect |
| `robot_positions` | `[{ id, x, y, yaw, distanceToHome, slope }, …]` | Broadcast periodically (`POSITIONS_PERIOD_SEC`, $\ge 1\text{ Hz}$) |
| `slope_update` | `{ id, slope }` | `FLAT`, `UP`, or `DOWN` on every change and on connect (R.F.28) |
| `map_update` | `{ image, width, height, resolution, origin: { x, y } }` | Whenever `/map` updates (throttled to 1 Hz, encoded as `data:image/png;base64,...`) |
| `trajectory_update` | `{ id, status, mode, waypointIndex, waypointCount, waypoints, message, patrol, lap }` | On change and on connect (`status`: `RUNNING` \| `SUCCEEDED` \| `BLOCKED` \| `CANCELED`) |
| `patrol_snapshot` | `{ id, missionId, robot, checkpoint, checkpointCount, lap, at, position, hasImage, image }` | When a patrolling robot captures a checkpoint snapshot (R.F.29) |
| `semantic_objects_update` | `[{ id, category, x, y, confidence, detectedBy }, …]` | When fleet semantic detections change, on mission start (cleared), and on connect |
| `safety_alert` | `{ id, robot, cause, at, distance, position }` | Once per safety stop or fall (historical alerts fetched via `GET /api/alerts`) |
| `geofence_update` | `{ zone }` | On set/delete (including auto-removal on RTH) and on connect |
| `obstacles_update` | `[obstacle, …]` | On add/remove and on connect |
| `missions_update` | *(none)* | When a mission starts, logs an event, finishes, or is deleted |
| `command_progress` | `{ step, status, message }` | Step-by-step NL execution updates (`running`, `done`, `failed`, `cancelled`) and final plan summary (`step: null`) |

---

## ROS 2 Interface (Backend ↔ Robot via `rosbridge`)

`robot_client.py` connects to `rosbridge_server` (`:9090`). Only the services and topics below are whitelisted in `sim.launch.py` and `exploration.launch.py` (enforced by automated tests in `go2_bringup`).

### Services (Backend → Robot)

| Service | ROS 2 Type | Served by | Purpose |
|---|---|---|---|
| `/{robot_id}/start_mission` | `go2_msgs/srv/StartMission` | `node_controller` → `state_manager` | Start autonomous mission behavior (`frontier_exploration`) (R.F.2, R.F.4) |
| `/{robot_id}/stop_mission` | `go2_msgs/srv/StopMission` | `node_controller` → `state_manager` | Stop active exploration, patrol, RTH, trajectory, or identify in $< 1\text{ s}$ (R.F.2) |
| `/{robot_id}/identify` | `go2_msgs/srv/SelfIdentify` | `state_manager` | 3 s trunk-roll identify gesture (R.F.1) |
| `/{robot_id}/return_home` | `go2_msgs/srv/ReturnHome` | `state_manager` | Cancel active task, clear geofence, and navigate to `home_pose` within 1 m (R.F.6, R.F.7) |
| `/{robot_id}/set_battery_threshold` | `go2_msgs/srv/SetBatteryThreshold` | `state_manager` | Update low-battery auto-RTH threshold (`0`–`100%`) (R.F.7) |
| `/{robot_id}/follow_trajectory` | `go2_msgs/srv/FollowTrajectory` | `state_manager` | Navigate sequential waypoints in the `map` frame (R.F.13, R.F.14) |
| `/{robot_id}/start_patrol` | `go2_msgs/srv/StartPatrol` | `state_manager` | Loop through checkpoints, pause SLAM updates, and capture camera snapshots (R.F.29) |
| `/{robot_id}/set_geofence` | `go2_msgs/srv/SetGeofence` | `state_manager` | Validate (`validate_only`) or apply/clear convex polygon safety zone (R.F.19) |
| `/spawn_obstacle` | `go2_msgs/srv/SpawnObstacle` | `obstacle_bridge` | Spawn a static box/cylinder or Gazebo model in simulation (R.F.18) |
| `/remove_obstacle` | `go2_msgs/srv/RemoveObstacle` | `obstacle_bridge` | Remove one or all spawned obstacles (R.F.18) |

### Topics Subscribed by Backend (Robot → Backend)

| Topic | ROS 2 Type | Published by | Purpose |
|---|---|---|---|
| `/{robot_id}/robot_state` | `go2_msgs/msg/RobotState` | `state_manager` (2 Hz) → `node_controller` (+ TF `pose`) | Live state, battery %, map-frame pose, `mission_distance`, `distance_to_home`, `reason`, and `slope` (R.F.3, R.F.28) |
| `/{robot_id}/trajectory_status` | `go2_msgs/msg/TrajectoryStatus` | `state_manager` (2 Hz) | Current waypoint/checkpoint index, total count, lap, waypoints, and status |
| `/{robot_id}/patrol_snapshot` | `go2_msgs/msg/PatrolSnapshot` | `state_manager` | Checkpoint index, lap, position, timestamp, and RGB `sensor_msgs/Image` at the end of each pause (R.F.29) |
| `/{robot_id}/semantic_objects` | `go2_msgs/msg/SemanticObjectArray` | `semantic_detector` | Confirmed semantic objects (`hazard`, `pillar`, `crate`) in the `map` frame |
| `/{robot_id}/safety_alert` | `go2_msgs/msg/SafetyAlert` | `cliff_guard`, `state_manager` | Edge-of-drop stop (`CLIFF`), depth camera silence (`SENSOR_SILENT`), or IMU fall (`FALLEN`) |
| `/map` | `nav_msgs/msg/OccupancyGrid` | `map_merger` / `slam_toolbox` | Live occupancy grid rendered to PNG (`map_image.py`) and used by `path_planner.py` (R.F.8, R.F.14) |

### Topics Published by Backend (Backend → Robot)

| Topic | ROS 2 Type | Consumed by | Purpose |
|---|---|---|---|
| `/{robot_id}/heartbeat` | `std_msgs/msg/Empty` | `state_manager` (`FallbackService`) | 1 Hz ground-station liveness heartbeat; silence beyond `heartbeat_timeout_seconds` (3 s) during an active mission triggers automatic fallback (`return_to_base` or `safe_stop`) |

---

## Persistence & Comparative Analyses (R.F.12, R.F.16, R.F.17, R.F.29)

- **TinyDB & disk storage (`website/backend/data/`):**
  - `missions.json` : mission start timestamp, kind (`EXPLORATION` or `PATROL`), participating robots, chronological state & safety events, per-robot `mission_distance`, final occupancy map snapshot, detected semantic objects, placed obstacles, patrol checkpoints/snapshot metadata, and 5 s telemetry samples `{ robot, at, battery, distance }`.
  - `snapshots/<missionId>/<snapshotId>.jpg` : JPEG images captured during patrol missions (R.F.29).
  - `alerts.json` : timestamped safety alerts across sessions.
  - `geofence.json` : active fleet safety zone across backend restarts.
- **Fleet auto-RTH propagation (`fleet.py`, R.F.7):** whenever any robot transitions to `RETURNING` (for instance, hitting its battery threshold), the backend removes the active safety zone and commands the rest of the fleet to return to base as well.
- **Comparative analyses (`mission_analysis.py`, R.F.16):** the **Analyses** page compares completed missions (`IDLE` or `ERROR` for all participating robots) across two charts and a summary table:
  - **Vitesse d'exploration par mission ($\text{m}^2/\text{min}$)** : known area (free + occupied cells) in the mission's saved map divided by mission duration.
  - **Batterie selon la distance parcourue** : mean fleet battery percentage plotted against cumulative fleet distance (ignoring $< 5\text{ cm}$ stationary pose jitter), with energy autonomy reported in $\text{m}/\%$.
