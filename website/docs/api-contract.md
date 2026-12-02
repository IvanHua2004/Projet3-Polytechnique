# API Contract

Interfaces between:
- **Frontend ↔ Backend** — Angular operator dashboard (`:8080`, proxied via Nginx or Angular dev proxy) consuming REST endpoints and Socket.IO streams on `:5050`.
- **Backend ↔ Ollama** — local LLM server (`http://ollama:11434`, model `qwen2.5:3b`) translating natural-language operator commands (R.F.21).
- **Backend ↔ Robot** — the robots' ROS 2 services and topics, reached over WebSocket through a single whitelisted `rosbridge_server` on port `9090` (`website/backend/robot_client.py` via `roslibpy`).

Base URL (HTTP REST): `http://<backend-host>:5050`
Base URL (Socket.IO, frontend ↔ backend): `ws://<backend-host>:5050/socket.io/`
Base URL (rosbridge, backend ↔ robot): `ws://<robot-host>:9090`

All request and response bodies are JSON unless noted. User-facing `message` strings are in French; internal ROS node logs stay in English.

---

## Conventions

### `RobotState`

The names and numbers of `go2_msgs/msg/RobotState`. Each robot publishes the numeric constant, `robot_client.py` (`STATE_NAMES`) converts it to the string name, and the string name is what the frontend receives.

| `go2_msgs` | Name | Meaning |
|---|---|---|
| `0` | `IDLE` | Ready, standing idle, no mission running |
| `1` | `EXPLORING` | Autonomous frontier exploration in progress (R.F.4) |
| `2` | `RETURNING` | Navigating back to its start/home position (R.F.6, R.F.7) |
| `3` | `ERROR` | Fault reported by the robot (e.g. IMU fall or failed RTH after retries), carrying a French `reason` |
| `4` | `IDENTIFYING` | Executing the 3 s trunk-roll identify gesture (R.F.1) |
| `5` | `STARTING` | Mission start requested, waiting for the behavior service to confirm |
| `6` | `NOT_READY` | Connected, but its Nav2 stack is still activating at startup; transitions to `IDLE` automatically |
| `7` | `NAVIGATING` | Following a manual waypoint trajectory or a selected A* destination path (R.F.13, R.F.14), or walking into a newly applied safety zone |
| — | `OFFLINE` | Backend-only state: no `robot_state` received for `OFFLINE_TIMEOUT_SEC` (3 s), or none received yet |

### `Point`

Coordinates are expressed in metres in the shared `map` frame:

```json
{ "x": 0.0, "y": 0.0 }
```

---

## HTTP Routes (Frontend ↔ Backend)

### Robots & Trajectories

| Method | Path | Description |
|---|---|---|
| `GET` | `/api/robots` | List configured robots (`ROBOT_IDS`) with their latest `state`, `battery`, `distanceToHome`, and `reason` |
| `POST` | `/api/robots/:id/identify` | Trigger a 3 s visible trunk-roll identify reaction (R.F.1, simulation) |
| `POST` | `/api/robots/:id/trajectory` | Send 1 to 50 waypoints to follow in order (`WAYPOINTS` for R.F.13, or `DESTINATION` for R.F.14) |
| `DELETE` | `/api/robots/:id/trajectory` | Cancel that robot's active trajectory, or clear a `BLOCKED` trajectory alert |
| `GET` | `/api/robots/:id/paths?x=&y=` | Compute 3 distinct candidate A* paths from the robot's current pose to `(x, y)` (R.F.14) |

```jsonc
// GET robots: battery is null until the robot's first robot_state message
// → 200 { "robots": [{ "id": "go2_1", "state": "IDLE", "battery": 87.5 }] }

// POST identify: 200 accepted, 409 refused (unknown robot, mission running,
// already identifying), 503 robot unreachable. The robot_state that follows
// says IDENTIFYING for the length of the gesture, then IDLE.
// → 200 { "id": "go2_1", "accepted": true, "message": "Identifying" }

// POST trajectory: 1 to 50 waypoints in the map frame. 200 accepted, 400 bad
// waypoints, 409 refused (robot not IDLE, Nav2 not ready), 503 unreachable.
// mode is WAYPOINTS (default) or DESTINATION, the path chosen among GET paths.
{ "waypoints": [{ "x": 1.0, "y": 2.0 }, { "x": 3.5, "y": -1.2 }], "mode": "WAYPOINTS" }
// → 200 { "id": "go2_1", "accepted": true, "message": "Following 2 waypoint(s)" }

// GET paths?x=1&y=2: 200, 400 bad destination, 409 no map, no robot position,
// destination outside the navigable space or the safety zone, or no path.
// The paths stay inside the safety zone, at least 0.35 m from its edge.
// → 200 { "id": "go2_1", "destination": { "x": 1, "y": 2 }, "paths": [
//   { "id": "path-1", "length": 4.2, "waypoints": [{ "x": 1, "y": 2 }] }, ...] }
// The chosen path's waypoints are then sent with POST trajectory.

```

### Missions

| Method | Path | Description |
|---|---|---|
| POST | `/api/missions/start` | Start a new mission |
| POST | `/api/missions/end` | End the active mission |
| POST | `/api/missions/return-to-base` | Send the whole fleet back to start and remove the safety zone (R.F.6). A robot that starts back on its own, under the battery threshold, takes the fleet with it (R.F.7) |
| POST | `/api/missions/save` | Persist a completed mission's summary |
| GET | `/api/missions` | List past missions, sortable by any saved attribute (R.F.12) |
| GET | `/api/missions/:id` | Mission detail |
| GET | `/api/missions/:id/logs` | Debug log, on demand only (R.C.1) |
| DELETE | `/api/missions/:id` | Delete a mission that is over → 200 `{ id, message }`, 404 unknown, 409 still running |
| DELETE | `/api/missions` | Delete every mission that is over, or only those of `?ids=1,2,3`; running and unknown ones are skipped, so `deleted` may be 0 → 200 `{ deleted, message }`; 400 unless `ids` is digits and commas (an empty `?ids=` included, never read as every mission) |
| GET | `/api/missions/:id/map` | Saved map, for replay (R.F.8, R.F.17) |
| GET | `/api/missions/:id/map/png` | Export saved map as PNG image (with semantic objects and placed obstacles) |
| GET | `/api/missions/:id/map/jpg` | Export saved map as JPEG image (with semantic objects and placed obstacles) |
| GET | `/api/missions/:id/map/pgm` | Export saved map as ROS2 PGM (P5) |
| GET | `/api/missions/:id/map/yaml` | Export saved map metadata as ROS2 YAML |
| GET | `/api/missions/:id/snapshots` | A patrol's photos, with their robot, checkpoint, lap and time (R.F.29) |
| GET | `/api/missions/:id/snapshots/:snapshotId/image` | One photo, as `image/jpeg` (R.F.29) |
| GET | `/api/missions/analysis` | Figures of the completed missions, for the "Analyses" page (R.F.16) |

```jsonc
// POST save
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

### Fleet Mission Control & Mission History

| Method | Path | Description |
|---|---|---|
| `POST` | `/api/mission/start` | Start autonomous exploration on `{ robots }` (empty/omitted = all `ROBOT_IDS`) and open a new mission record (R.F.2, R.F.4) |
| `POST` | `/api/mission/stop` | Stop the active mission in $< 1\text{ s}$ on `{ robots }` (skips robots currently on a manual trajectory) and cancel any running NL plan (R.F.2) |
| `POST` | `/api/missions/return-to-base` | *(Aliases: `/api/mission/return-to-base`, `/api/mission/return_home`)* Remove the fleet safety zone and command every non-returning robot to return to its start pose (R.F.6) |
| `GET` | `/api/missions` | List recorded missions with `?limit=&sort=&order=` (`sort`: `date`\|`duration`\|`robots`\|`distance`, `order`: `desc`\|`asc`) (R.F.12) |
| `GET` | `/api/missions/:id/logs` | Fetch full mission details and chronological debug event log on demand (R.C.1) |
| `GET` | `/api/missions/:id/map` | Fetch the saved occupancy map PNG and metadata for a finished mission (R.F.8, R.F.17) |
| `GET` | `/api/missions/analysis` | Comparative metrics across completed missions, oldest first, for the **Analyses** page (R.F.16) |
| `DELETE` | `/api/missions/:id` | Delete one finished mission (`200`, `404` unknown, `409` still running) |
| `DELETE` | `/api/missions` | Delete all finished missions, or only `?ids=1,2,3` (running missions are preserved) |

> **Note on legacy contract stubs:** `/api/robots/:id/goto`, `/api/missions/start`, `/api/missions/end`, `/api/missions/save`, and `GET /api/missions/:id` exist in `api_routes.py` only as unimplemented `418` placeholders from the initial draft contract; the dashboard uses `/api/mission/start`, `/api/mission/stop`, `/api/robots/:id/trajectory`, and `GET /api/missions/:id/logs` above, and missions are persisted automatically by `mission_logger.py`.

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

// POST /api/mission/stop
// → 200 { "status": "stopped", "robots": ["go2_1", "go2_2"], "results": { ... } }

// POST /api/missions/return-to-base
// → 200 { "status": "returning", "robots": ["go2_1", "go2_2"], "results": { ... } }

// GET /api/missions?limit=10&sort=date&order=desc
// status: "starting" | "inProgress" | "finished" | "failed" | "interrupted"
// → 200
{
  "missions": [
    {
      "id": 3,
      "startedAt": "2026-10-30T18:02:11+00:00",
      "eventCount": 6,
      "distance": 19.85,
      "duration": 125,
      "robots": ["go2_1", "go2_2"],
      "status": "finished"
    }
  ],
  "total": 37
}

// GET /api/missions/3/logs: kind is EXPLORATION or PATROL
// → 200
{
  "id": 3,
  "startedAt": "2026-10-30T18:02:11+00:00",
  "kind": "EXPLORATION",
  "events": [{ "robot": "go2_1", "event": "EXPLORING", "at": "2026-10-30T18:02:15+00:00" }],
  "distances": { "go2_1": 12.35, "go2_2": 7.5 },
  "duration": 125,
  "robots": ["go2_1", "go2_2"],
  "status": "finished"
}

// GET /api/missions/3/map
// → 200
{
  "image": "data:image/png;base64,...",
  "width": 244,
  "height": 205,
  "resolution": 0.05,
  "origin": { "x": -6.1, "y": -5.1 }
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

### Patrol (R.F.29)

Each robot walks its own ordered list of checkpoints, in the shared map frame, and
starts over after the last one until the operator stops the patrol. At each
checkpoint it stands still for `patrol_dwell_seconds` (3 s, never under 2 s) and
photographs it with its mono camera. Its map stays as it was until the patrol ends:
a patrolling robot does not map. The robots of one start are one mission, of
kind `PATROL`, which keeps their checkpoints and the photos' details; the pictures
are JPEG files under `data/snapshots/<missionId>/<snapshotId>.jpg`.

| Method | Path | Description |
|---|---|---|
| GET | `/api/patrol` | The running patrol, or the last one, with its checkpoints and photos |
| GET | `/api/patrol/checkpoints` | The checkpoints of the configuration file, `config/patrol.json` (or `PATROL_CONFIG_PATH`) |
| POST | `/api/patrol/start` | Start a patrol, one loop per robot; 409 while a mission runs |
| POST | `/api/patrol/stop` | Stop it |

```jsonc
// POST patrol/start: 2 to 50 checkpoints per robot. 400 bad body, and 400 before any
// robot is asked when no map has arrived yet or a checkpoint is off the latest map or
// on one of its unknown cells (a detected obstacle is explored): { "status": "error",
// "message": "go2_2 : point(s) de contrôle 2, 3 dans une zone non explorée de la carte" }.
// Otherwise the status and results of POST /api/mission/start: 200 if at least one robot accepted,
// and the patrol goes on with those; 409 none accepted (robot not IDLE, Nav2 not
// ready, battery low); 503 none reachable.
{ "robots": { "go2_1": [{ "x": 1.0, "y": 1.5 }, { "x": -1.0, "y": 1.5 }],
              "go2_2": [{ "x": 3.5, "y": 1.5 }, { "x": 5.5, "y": 1.5 }, { "x": 5.5, "y": -1.5 }] } }
// → 200 { "status": "moving", "robots": ["go2_1", "go2_2"], "missionId": 7,
//         "results": { "go2_1": { "accepted": true, "message": "Patrouille de 2 point(s) de contrôle" }, ... } }

// POST patrol/stop: { "robots": [...] }, or no body for the robots of the running
// patrol; 409 when there is none. Same answer as POST /api/mission/stop. The mission
// ends when its robots are all IDLE: finished, or failed if one found no checkpoint
// it could reach (a TRAJECTORY_BLOCKED event).

// GET patrol/checkpoints: robots missing from ROBOT_IDS are left out. 404 no file,
// 500 a file that does not hold 2 to 50 checkpoints per robot.
// → 200 { "robots": { "go2_1": [{ "x": 1.0, "y": 1.5 }, ...] } }

// GET patrol: null before the first patrol.
// → 200 { "patrol": { "id": 7, "startedAt": "...", "running": true, "robots": ["go2_1", "go2_2"],
//                     "checkpoints": { "go2_1": [...], "go2_2": [...] }, "snapshots": [snapshot, ...] } }

// GET missions/7/snapshots: in the order they were taken; 404 no such mission.
// checkpoint counts from 0, lap from 1; at is when the backend received it. image is
// null when the camera sent nothing during the pause (camera left out of the launch).
// → 200 { "snapshots": [{ "id": 1, "missionId": 7, "robot": "go2_1", "checkpoint": 0,
//         "checkpointCount": 2, "lap": 1, "at": "2026-11-25T17:02:11+00:00",
//         "position": { "x": 1.0, "y": 1.5 }, "hasImage": true,
//         "image": "/api/missions/7/snapshots/1/image" }] }
```

### Safety Zone / Geofence (R.F.19)

One rectangular zone for the whole fleet in the `map` frame (each side $\ge 1.5\text{ m}$, area $\ge 4\text{ m}^2$). Stored in `data/geofence.json`, validated atomically across all online robots (`validate_only=true`) before being applied, and automatically re-sent to robots coming back online. Any manual or automatic return-to-base removes the zone (R.F.6, R.F.7), and `PUT` returns `409` while any robot is `RETURNING`.

| Method | Path | Description |
|---|---|---|
| `GET` | `/api/geofence` | Current fleet safety zone → `{ zone }` (`null` when none) |
| `PUT` | `/api/geofence` | Validate on every robot first, then apply to the fleet (`200`, `400`, `409`, `503`) |
| `DELETE` | `/api/geofence` | Remove the safety zone from every robot → `200 { zone: null, message, results }` |

```jsonc
// PUT /api/geofence
{ "min": { "x": -1.0, "y": -2.0 }, "max": { "x": 3.0, "y": 1.0 } }
// → 200
{
  "zone": { "min": { "x": -1.0, "y": -2.0 }, "max": { "x": 3.0, "y": 1.0 } },
  "message": "Zone de sécurité appliquée",
  "results": { "go2_1": { "accepted": true, "message": "Zone de sécurité appliquée" } }
}
```

### Dynamic Obstacles — Simulation (R.F.18)

Forwards obstacle placement and removal to `obstacle_bridge` (`/spawn_obstacle`, `/remove_obstacle`).

| Method | Path | Description |
|---|---|---|
| `GET` | `/api/obstacles` | List obstacles added from the dashboard → `{ obstacles: [...] }` |
| `POST` | `/api/obstacles` | Spawn a static `box` or `cylinder` in Gazebo (`200`, `400`, `409`, `503`) |
| `DELETE` | `/api/obstacles/:name` | Remove a named obstacle (`200`, `409`, `503`) |
| `DELETE` | `/api/obstacles` | Remove every obstacle managed by `obstacle_bridge` |

```jsonc
// POST /api/obstacles
{
  "shape": "box",          // "box" | "cylinder"
  "color": "#e6661a",      // #rrggbb
  "size": 0.5,             // side or diameter, 0.2 to 2.0 m
  "height": 1.0,           // 0.3 to 2.0 m (below 0.30 m the 2D scan misses it)
  "x": 2.0,
  "y": -1.5,
  "force": false           // bypass corridor/spacing checks, never onto a robot
}
// → 200
{
  "obstacle": { "name": "obstacle_1", "shape": "box", "color": "#e6661a", "size": 0.5, "height": 1.0, "x": 2.0, "y": -1.5 },
  "message": "ajouté obstacle_1 en (2.00, -1.50)"
}
```

### Simulation Reset

| Method | Path | Description |
|---|---|---|
| `POST` | `/api/simulation/reset` | Relaunch the simulation on a new random world, in the same container, through the robot's `/reset_simulation` (`std_srvs/srv/Trigger`). `200` accepted, `409` refused (already resetting, or a launch not under `sim_supervisor.sh`), `503` unreachable → `{ accepted, message }` |

Running missions are closed as interrupted, with their map, and the battery threshold goes back to its default. Once the old simulation is gone, the live map, obstacles, semantic objects, trajectories and safety zone are forgotten and `simulation_reset` is sent.

### Safety Alerts

Recorded in `data/alerts.json` (and logged in the active mission as `ALERT_<cause>`) whenever `cliff_guard` stops a robot short of a drop or loses the D455 depth stream, or when `go2_state_manager` detects a fall on the IMU.

| Method | Path | Description |
|---|---|---|
| `GET` | `/api/alerts?limit=` | Most recent safety alerts first → `{ alerts: [...], total }` (`400` if `limit` is not a positive integer) |

```jsonc
// Alert object
// cause: "CLIFF" | "SENSOR_SILENT" | "FALLEN" | "UNKNOWN"
{
  "id": 7,
  "robot": "go2_1",
  "cause": "CLIFF",
  "at": "2026-11-11T19:02:15+00:00",
  "distance": 0.83,
  "position": { "x": 2.4, "y": -1.1 }
}
```

### Natural-Language Commands (R.F.21)

Translates French or English operator instructions into a structured plan via local Ollama (`qwen2.5:3b`, `nl_translator.py`). Nothing executes until the operator confirms via `/api/command/execute` (`command_executor.py`).

| Method | Path | Description |
|---|---|---|
| `POST` | `/api/command/interpret` | `{ text }` (1–300 chars) → `200 { understood, summary, steps }`, `400` invalid text, `503` Ollama unavailable |
| `POST` | `/api/command/execute` | `{ steps }` re-validated by `CommandPlanSchema` → `202 { status: "running", steps: N }`, `400` bad schema, `409` another plan running |

```jsonc
// Plan step schema
{
  "action": "wait",   // "start_mission" | "stop_mission" | "return_to_base" | "identify" | "wait" | "open_page"
  "robots": [],       // [] targets every robot in ROBOT_IDS, or e.g. ["go2_1"]
  "seconds": 120,     // > 0 only for "wait", 0 otherwise
  "page": ""          // "" | "home" | "robot_stats" | "missions" | "history" | "analysis" | "maps"
}
```

### Battery Configuration (R.F.7)

| Method | Path | Description |
|---|---|---|
| `GET` | `/api/config/battery-threshold` | Current low-battery auto-RTH threshold → `{ threshold }` (default `30.0`) |
| `PUT` | `/api/config/battery-threshold` | `{ threshold, robots? }` (`0`–`100`) → updates backend and calls `/{id}/set_battery_threshold` on the fleet |

---

## Socket.IO Events (Backend → Frontend)

All real-time streams share a single Socket.IO connection on port `5050` (`website/backend/socket_events.py` ↔ `website/frontend/src/app/services/robot-socket.service.ts`). On `(re)connect`, the backend immediately emits the current `state_update`, `battery_update`, `map_update` (if available), `obstacles_update`, active `trajectory_update`s, and `geofence_update`.

| Event (`SocketEvent`) | Payload | Trigger / Rate |
|---|---|---|
| `state_update` | `{ id, state, reason? }` | On state transition (and on connect); `reason` included when `state === "ERROR"` |
| `battery_update` | `{ id, battery }` | Whenever battery changes by $\ge 0.1\,\%$, `null` when `OFFLINE`, and on connect |
| `robot_positions` | `[{ id, x, y, yaw, distanceToHome }, …]` | Broadcast periodically (`POSITIONS_PERIOD_SEC = 0.5 s`, 2 Hz) |
| `map_update` | `{ image, width, height, resolution, origin: { x, y } }` | Whenever `/map` updates (throttled to 1 Hz, encoded as `data:image/png;base64,...`) |
| `trajectory_update` | `{ id, status, mode, waypointIndex, waypointCount, waypoints, message, patrol, lap }` | On change and on connect (`status`: `RUNNING` \| `SUCCEEDED` \| `BLOCKED` \| `CANCELED`) |
| `safety_alert` | `{ id, robot, cause, at, distance, position }` | Once per safety stop or fall (not replayed on connect; fetched via `GET /api/alerts`) |
| `patrol_snapshot` | `snapshot` | A patrolling robot photographed a checkpoint, in the shape of `GET /api/missions/:id/snapshots` (R.F.29) |
| `geofence_update` | `{ zone }` | On set/delete (including auto-removal on RTH) and on connect |
| `obstacles_update` | `[obstacle, …]` | On add/remove and on connect |
| `missions_update` | *(none)* | When a mission starts, logs an event, finishes, or is deleted; prompts dashboard refresh |
| `command_progress` | `{ step, status, message }` | Step-by-step execution updates (`running`, `done`, `failed`, `cancelled`) and final plan summary (`step: null`) |
| `slope_update` | `{ id, slope }` | `FLAT`, `UP` or `DOWN` (R.F.28), on every change and on connect |
| `simulation_reset` | *(none)* | The old simulation is gone: the dashboard forgets its map and everything placed on it |
| `semantic_objects_update` | `[object, …]` | Semantic objects detected by the fleet, on every change and on connect |

---

## ROS 2 Interface (Backend ↔ Robot via `rosbridge`)

`robot_client.py` connects to `rosbridge_server` (`:9090`). Only the services and topics below are whitelisted in `sim.launch.py` and `exploration.launch.py`.

### Services (Backend → Robot)

| Service | ROS 2 Type | Served by | Purpose |
|---|---|---|---|
| `/{robot_id}/start_mission` | `go2_msgs/srv/StartMission` | `node_controller` → `state_manager` | Start mission behavior (`frontier_exploration`) (R.F.2, R.F.4) |
| `/{robot_id}/stop_mission` | `go2_msgs/srv/StopMission` | `node_controller` → `state_manager` | Stop active exploration, RTH, trajectory, or identify in $< 1\text{ s}$ (R.F.2) |
| `/{robot_id}/identify` | `go2_msgs/srv/SelfIdentify` | `state_manager` | 3 s trunk-roll identify gesture (R.F.1, simulation) |
| `/{robot_id}/return_home` | `go2_msgs/srv/ReturnHome` | `state_manager` | Cancel active task, clear geofence, and navigate to `home_pose` within 1 m (R.F.6, R.F.7) |
| `/{robot_id}/set_battery_threshold` | `go2_msgs/srv/SetBatteryThreshold` | `state_manager` | Update low-battery auto-RTH threshold (`0`–`100%`) (R.F.7) |
| `/{robot_id}/follow_trajectory` | `go2_msgs/srv/FollowTrajectory` | `state_manager` | Navigate sequential waypoints in the `map` frame (R.F.13, R.F.14) |
| `/{robot_id}/set_geofence` | `go2_msgs/srv/SetGeofence` | `state_manager` | Validate (`validate_only`) or apply/clear convex polygon safety zone (R.F.19) |
| `/{robot_id}/start_patrol` | `go2_msgs/srv/StartPatrol` | `state_manager` | Loop over checkpoints until `stop_mission` (R.F.29) |
| `/spawn_obstacle` | `go2_msgs/srv/SpawnObstacle` | `obstacle_bridge` | Spawn a static box/cylinder in Gazebo (R.F.18, simulation) |
| `/remove_obstacle` | `go2_msgs/srv/RemoveObstacle` | `obstacle_bridge` | Remove one or all spawned obstacles (R.F.18, simulation) |

### Topics (Robot → Backend)

| Topic | ROS 2 Type | Published by | Purpose |
|---|---|---|---|
| `/{robot_id}/robot_state` | `go2_msgs/msg/RobotState` | `state_manager` (2 Hz) → `node_controller` (+ TF `pose`) | Live state, battery %, map-frame pose, `mission_distance`, `distance_to_home`, error `reason` (R.F.3), and `slope` (`SLOPE_FLAT`, `SLOPE_UP`, `SLOPE_DOWN`, R.F.28) |
| `/{robot_id}/trajectory_status` | `go2_msgs/msg/TrajectoryStatus` | `state_manager` (2 Hz) | Current waypoint index, total count, waypoints, and trajectory status |
| `/{robot_id}/safety_alert` | `go2_msgs/msg/SafetyAlert` | `cliff_guard`, `state_manager` | Edge-of-drop stop (`CLIFF`), depth camera silence (`SENSOR_SILENT`), or IMU fall (`FALLEN`) |
| `/{robot_id}/patrol_snapshot` | `go2_msgs/msg/PatrolSnapshot` | `state_manager` | One per checkpoint reached, at the end of the pause (R.F.29) |
| `/map` | `nav_msgs/msg/OccupancyGrid` | `map_merger` (multi-robot) or `slam_toolbox` (single-robot) | Live occupancy grid rendered to PNG (`map_image.py`) and used by `path_planner.py` (R.F.8, R.F.9, R.F.14) |

### Topics (Backend → Robot)

| Topic | ROS 2 Type | Consumed by | Purpose |
|---|---|---|---|
| `/{robot_id}/heartbeat` | `std_msgs/msg/Empty` | `state_manager` (`fallback_service.cpp`) | Ground-station liveness at 1 Hz; once seen, silence during a mission triggers the fallback (return home or safe stop) |

---

## Persistence & Comparative Analyses (R.F.12, R.F.16, R.F.17)

- **TinyDB files (`website/backend/data/`):**
  - `missions.json` : mission start timestamp, participating robots, chronological state & safety events, per-robot `mission_distance`, final base64 PNG map snapshot, and 5 s telemetry samples `{ robot, at, battery, distance }`.
  - `alerts.json` : timestamped safety alerts across sessions.
  - `geofence.json` : active fleet safety zone across backend restarts.
- **Fleet auto-RTH propagation (`fleet.py`, R.F.7):** whenever any robot transitions to `RETURNING` (for instance, hitting its battery threshold), the backend removes the active safety zone and commands the rest of the fleet to return to base as well.
- **Comparative analyses (`mission_analysis.py`, R.F.16):** the **Analyses** page compares completed missions (`IDLE` or `ERROR` for all participating robots) across two charts and a summary table:
  - **Vitesse d'exploration par mission ($\text{m}^2/\text{min}$)** : known area (free + occupied cells) in the mission's saved map divided by mission duration.
  - **Batterie selon la distance parcourue** : mean fleet battery percentage plotted against cumulative fleet distance, with energy autonomy reported in $\text{m}/\%$.
