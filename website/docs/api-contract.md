# API Contract

Interfaces between:
- **Frontend ↔ Backend** — Angular dashboard consuming robot/mission data.
- **Robot ↔ Backend** — the robot's ROS services and topics, reached through its rosbridge server. No HTTP on this side.

Base URL (HTTP): `http://<backend-host>:5050`
Base URL (WebSocket, frontend): `ws://<backend-host>:5050`
Base URL (rosbridge, backend → robot): `ws://<robot-host>:9090`

All bodies are JSON unless noted.

---

## Conventions

### `RobotState`

The names and numbers of `go2_msgs/msg/RobotState`. The robot sends the number,
`robot_client.py` (`STATE_NAMES`) turns it into the name, and the name is what
the frontend receives.

| `go2_msgs` | Value | Meaning |
|---|---|---|
| `0` | `IDLE` | Ready, no mission running |
| `1` | `EXPLORING` | Mission in progress |
| `2` | `RETURNING` | Heading back to start position |
| `3` | `ERROR` | Robot reported a fault, or its algorithm exited unexpectedly |
| `4` | `IDENTIFYING` | Identifying itself |
| `5` | `STARTING` | Mission requested, waiting for the robot to be ready to launch it |
| `6` | `NOT_READY` | Connected, but its leg controller is not active yet (simulation still starting): it can neither identify itself nor walk. Becomes `IDLE` by itself |
| `7` | `NAVIGATING` | Following a manual trajectory (R.F.13) |
| — | `OFFLINE` | Backend only, not in `go2_msgs`: no `robot_state` from the robot for `OFFLINE_TIMEOUT_SEC` (3 s), or none yet. Sent as a `state_update` when a robot goes silent |

### `Point`
```json
{ "x": 0.0, "y": 0.0 }
```

---

## HTTP Routes (Frontend ↔ Backend)

### Robots

| Method | Path | Description |
|---|---|---|
| GET | `/api/robots` | List the configured robots (`ROBOT_IDS`) with their last state/battery |
| POST | `/api/robots/:id/identify` | Trigger a visible identify reaction, <3s (R.F.1). Simulation only for now, see below |
| POST | `/api/robots/:id/trajectory` | Send waypoints to follow in order (R.F.13) |
| DELETE | `/api/robots/:id/trajectory` | Stop that robot's trajectory, or clear a blocked one |
| GET | `/api/robots/:id/paths` | Get ≥3 candidate paths to a destination (R.F.14) |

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
  "date": "2026-09-11", "time": "14:30:00", "duration": 1234,
  "robots": ["robot-1", "robot-2"], "platform": "web", "distance": 42.7
}
// → 201 { "missionId": "mission-123", "status": "saved" }

// GET missions?limit=10: most recent first, without their events. No limit: all
// of them. 400 if limit is not a positive integer. total counts every mission.
// distance is the total its robots travelled, in metres, and duration its length in
// seconds: both null until the mission is over. robots are those that accepted the start.
// sort is date (default), duration, robots or distance, and order desc (default) or asc:
// 400 for any other value. Missions without the sorted attribute come last. The limit
// applies after the sort.
// → 200 { "missions": [{ "id": 3, "startedAt": "2026-10-30T18:02:11+00:00", "eventCount": 6,
//                        "distance": 19.85, "duration": 125, "robots": ["go2_1", "go2_2"],
//                        "status": "finished" }], "total": 37 }
// status: starting until one of its robots gets past STARTING, inProgress while it records, finished once every robot left it, failed if one
// left it in ERROR, interrupted if it never ended (another start, or a backend restart).

// GET missions/3/logs: 404 if there is no such mission. kind is EXPLORATION or PATROL.
// → 200 { "id": 3, "startedAt": "2026-10-30T18:02:11+00:00", "kind": "EXPLORATION",
//         "events": [{ "robot": "go2_1", "event": "EXPLORING", "at": "2026-10-30T18:02:15+00:00" }],
//         "distances": { "go2_1": 12.35, "go2_2": 7.5 }, "duration": 125, "robots": ["go2_1", "go2_2"],
//         "status": "finished" }

// GET missions/3/map: the map the dashboard last received before the mission ended,
// in the shape of map_update. 404 if there is no such mission, or it has no map:
// still running, or over before the robots sent one.
// → 200 { "image": "data:image/png;base64,...", "width": 244, "height": 205,
//         "resolution": 0.05, "origin": { "x": -6.1, "y": -5.1 } }

// GET missions/analysis: the completed missions only, oldest first. exploredAreaM2 is
// null without a saved map; distanceM and batteryUsed are null, and batteryCurve empty,
// for a mission recorded before the battery and the distance were.
// → 200 { "missions": [{ "id": 3, "startedAt": "2026-10-30T18:02:11+00:00", "durationSec": 760.0,
//         "robots": ["go2_1", "go2_2"], "exploredAreaM2": 118.48, "distanceM": 328.76,
//         "batteryUsed": 15.3, "batteryCurve": [{ "distance": 0.0, "battery": 98.0 }] }] }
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

### Obstacles (simulation)

The map page's edit mode drops obstacles into the simulated world: the backend
forwards each request to the robot's `obstacle_bridge` (`/spawn_obstacle`,
`/remove_obstacle`), whose placement rules may refuse a spot unless `force`.

| Method | Path | Description |
|---|---|---|
| GET | `/api/obstacles` | The obstacles the dashboard added → `{ obstacles: [obstacle, …] }` |
| POST | `/api/obstacles` | Drop one at a world point → 200 `{ obstacle, message }`, 400 bad request, 409 refused with the reason, 503 robot unreachable |
| DELETE | `/api/obstacles/:name` | Remove one → 200, 409 unknown to the bridge, 503 |
| DELETE | `/api/obstacles` | Remove every obstacle the bridge added, dashboard's and Gazebo window's |

```jsonc
// POST /api/obstacles. Metres, in the map's frame; only x and y are required.
{ "shape": "box",          // "box" | "cylinder"
  "color": "#e6661a",      // #rrggbb
  "size": 0.5,             // side or diameter, 0.2 to 2
  "height": 1.0,           // 0.3 to 2: below 0.30 m the lidar misses it
  "x": 2.0, "y": -1.5,
  "force": false }         // skip the placement rules, never onto a robot
// → 200 { "obstacle": { "name": "obstacle_1", "shape": "box", "color": "#e6661a",
//                       "size": 0.5, "height": 1.0, "x": 2.0, "y": -1.5 },
//         "message": "ajouté obstacle_1 en (2.00, -1.50)" }
```

### Natural-language commands (R.F.21)

The operator types an instruction in French or English. The backend asks a local
model served by Ollama (`nl_translator.py`; the `ollama` service in
`website/docker-compose.yml`, model `qwen2.5:3b`) to translate it into a plan of
known actions, the dashboard shows the plan, and nothing runs until the operator
confirms it. No internet is needed once the model is downloaded.

| Method | Path | Description |
|---|---|---|
| POST | `/api/command/interpret` | `{ text }`, 1 to 300 characters → 200 `{ understood, summary, steps }`. Runs nothing. 400 bad text, 503 Ollama unreachable or model not downloaded yet |
| POST | `/api/command/execute` | `{ steps }`, checked again → 202, then runs in the background (`command_executor.py`). 400 bad plan, 409 another plan still running |

```jsonc
// A step. robots [] means every robot; seconds only for wait, page only for open_page.
{ "action": "wait",   // start_mission | stop_mission | return_to_base | identify | wait | open_page
  "robots": [], "seconds": 120,
  "page": "" }        // "" | home | robot_stats | missions | history | analysis | maps (opened by the dashboard)
```

The plan stops at the first step no robot accepts. `POST /api/mission/stop`
cancels whatever the plan had left to do. A mission started by a plan is recorded
like any other.

### Safety alerts

A robot stops itself short of a drop, whatever is driving it (`cliff_guard`, in
`go2_nav`), or falls over and goes to `ERROR` (`go2_state_manager`), and says so
once as the stop begins. The backend dates the alert,
keeps it in `data/alerts.json`, mission or not, and adds it to the running
mission's events as `ALERT_<cause>`.

| Method | Route | Notes |
|---|---|---|
| GET | `/api/alerts?limit=` | The most recent alerts first → `{ alerts: [alert, …], total }`; 400 if `limit` is not a positive integer |

```jsonc
// An alert. cause: "CLIFF" (the ground ends in a drop in the robot's way),
// "SENSOR_SILENT" (the depth camera that watches for drops went quiet),
// "FALLEN" (the robot fell over and is in ERROR) or "UNKNOWN". at: when the
// backend received it. distance: metres from the robot's centre to the drop, 0
// when the cause has none. position: where the hazard is in the map frame, in
// metres: the one the robot sent, else the robot's last known position, else null.
// The mission event ALERT_<cause> carries the same position.
{ "id": 7, "robot": "go2_1", "cause": "CLIFF", "at": "2026-11-11T19:02:15+00:00", "distance": 0.83,
  "position": { "x": 2.4, "y": -1.1 } }
```

### Safety zone (R.F.19)

One rectangular zone for the whole fleet, in the map frame: the robots
navigate only inside it, and a robot outside walks in at once. The backend
keeps it in `data/geofence.json`, sends it to every robot in `ROBOT_IDS`
(`/{robot_id}/set_geofence`), and sends it again to a robot that comes back
online, or that was online but missed a change. A return to base removes it
(R.F.6, R.F.7), and PUT answers 409 while a robot is returning.

| Method | Path | Description |
|---|---|---|
| GET | `/api/geofence` | The zone in force → `{ zone }`, `null` when there is none |
| PUT | `/api/geofence` | Set the zone: each robot checks it first, and if one refuses, none takes it |
| DELETE | `/api/geofence` | Remove it from every robot → 200 `{ zone: null, message, results }` |

```jsonc
// PUT /api/geofence. Metres, in the map's frame, within ±1000. Each side at least
// 1.5 m and the area at least 4 m², or 400 with the reason, before any robot is asked.
{ "min": { "x": -1.0, "y": -2.0 }, "max": { "x": 3.0, "y": 1.0 } }
// → 200 set on every robot that answered; an OFFLINE robot gets it once back online
//   { "zone": { "min": ..., "max": ... }, "message": "Zone de sécurité appliquée",
//     "results": { "go2_1": { "accepted": true, "message": "Zone de sécurité appliquée" } } }
// → 409 a robot refused it, and no robot took it: zone is still the previous one
//   { "zone": null, "message": "go2_2 : La zone doit tenir dans l'aire d'opération",
//     "results": { ... } }
// → 503 a robot that is online did not answer, or none could be reached: no robot took it
```

A robot refuses a zone that leaves no point 0.7 m from every side (more than
1.4 m between opposite sides) or, on the physical robot, that crosses the lab's
delimited floor (R.O.2). The zone need not contain the robots or their bases: a
robot outside walks in. The backend retries a robot back online every 3 s, ten times, while it
refuses the zone.

Every `message` the site shows, the backend's and the robots', is in French;
the robots' logs stay in English.

### Config

| Method | Path | Description |
|---|---|---|
| GET / PUT | `/api/config/battery-threshold` | Auto return-to-base threshold, default 30% (R.F.7) |

---

## WebSocket Routes (Frontend ↔ Backend)

### `/ws/robots`
One connection, all robots, multiplexed by `type` + `id`.

| Type | Payload | Notes |
|---|---|---|
| `state_update` | `{ id, state, reason? }` | On every state change. `reason` only with `ERROR`, when the robot gave one (e.g. its fall) |
| `battery_update` | `{ id, battery }` | On every battery change |
| `position_update` | `{ id, position }` | On every position change |
| `obstacles_update` | `[obstacle, …]` | The dashboard's obstacles, after every add or removal and on connect |
| `missions_update` | none | A mission started, recorded an event or was deleted: the dashboard fetches the missions again |
| `safety_alert` | `alert` | A robot stopped itself; see Safety alerts above. Once per stop, not on connect |
| `patrol_snapshot` | `snapshot` | A patrolling robot photographed a checkpoint, in the shape of `GET /api/missions/:id/snapshots` (R.F.29) |
| `geofence_update` | `{ zone }` | The fleet's safety zone, `null` for none, after every change and on connect |
| `slope_update` | `{ id, slope }` | `FLAT`, `UP` or `DOWN` (R.F.28), on every change and on connect. `robot_positions`, every second, carries it too |

### `/ws/map`
One shared map per mission (not per-robot).

| Type | Payload | Notes |
|---|---|---|
| `map_update` | `{ data }` | Encoded occupancy grid or delta — shape TBD |

---

## ROS Interface (Robot ↔ Backend) — rosbridge

The backend is a `roslibpy` client of the robot's rosbridge server. Every name
is under `/{robot_id}/`, so one rosbridge serves several robots. rosbridge only
lets through the names listed in its whitelist (`sim.launch.py`), so each new
entry below must be added there too.

**Services (backend → robot)**. Each call gets an answer, `{ success, message }`.

| Service | Type | Notes | Status |
|---|---|---|---|
| `/{robot_id}/start_mission` | `go2_msgs/srv/StartMission` `{ robot_id, algorithm_id }` | | Implemented |
| `/{robot_id}/stop_mission` | `go2_msgs/srv/StopMission` `{ robot_id }` | Robot must be fully stopped in <1s (R.F.2) | Implemented |
| `/{robot_id}/identify` | `go2_msgs/srv/SelfIdentify` `{ robot_id }` | R.F.1. Answers at once; the robot wiggles its body for 3 s. Simulation only: nothing on the physical robot yet (`robot/docs/web-bridge.md`) | Implemented (sim) |
| `/{robot_id}/goto` | — `{ points }` | R.F.13 | To define |
| `/{robot_id}/return_to_base` | — | R.F.6 / auto-triggered for R.F.7 | To define |
| `/{robot_id}/set_geofence` | `go2_msgs/srv/SetGeofence` `{ robot_id, vertices, validate_only }` | R.F.19. `vertices`: the zone's corners in the map frame, a convex polygon; none removes it. `validate_only` checks the zone without applying it. Served by the state manager | Implemented |
| `/{robot_id}/set_battery_threshold` | — `{ value }` | R.F.7 | To define |
| `/spawn_obstacle` | `go2_msgs/srv/SpawnObstacle` `{ at_position, x, y, shape, color, size, height, force }` → also `{ name, x, y }` | R.F.18, `obstacle_bridge` | Implemented (sim) |
| `/remove_obstacle` | `go2_msgs/srv/RemoveObstacle` `{ name }`, empty for all | R.F.18 | Implemented (sim) |
| `/{robot_id}/start_patrol` | `go2_msgs/srv/StartPatrol` `{ robot_id, checkpoints }` | R.F.29. Ends with `stop_mission` | Implemented |

**Topics (robot → backend)**

| Topic | Type | Notes | Status |
|---|---|---|---|
| `/{robot_id}/robot_state` | `go2_msgs/msg/RobotState` | `state`, `battery_percent`, `pose`, `mission_distance`, `slope` (`SLOPE_FLAT`, `SLOPE_UP`, `SLOPE_DOWN`). Published by `node_controller` only, on every change and as a 1 Hz heartbeat. The backend forwards `state` changes for now | Implemented (`state`) |
| `/{robot_id}/safety_alert` | `go2_msgs/msg/SafetyAlert` | `cause` (0 `CLIFF`, 1 `SENSOR_SILENT`, 2 `FALLEN`), `stamp`, `distance`, `has_position`, `x`, `y`. Published by `cliff_guard` once as it stops the robot short of a drop, whatever was driving it, and by the state manager once when the robot falls over, before it reports `ERROR`. The backend dates it, logs it and forwards it as `safety_alert` | Implemented (sim) |
| `/{robot_id}/patrol_snapshot` | `go2_msgs/msg/PatrolSnapshot` | R.F.29. `checkpoint`, `checkpoint_count`, `lap`, `position`, `stamp`, `has_image`, `image` (`sensor_msgs/Image`, `rgb8` from Gazebo). One per checkpoint reached, at the end of the pause | Implemented |
| `/{robot_id}/map` | — | This robot's contribution; backend merges and republishes on `/ws/map` | To define |

---

## What is implemented today

The rest of this file is the target. This section is what actually runs, so
that anyone reading the code is not left guessing which of the two they are
looking at.

**Robot ↔ backend**: of the ROS interface above, `start_mission`,
`stop_mission`, `identify` (simulation only) and the `state` field of `robot_state` are wired. The robot runs
`rosbridge_server` on port 9090, which exposes its ROS graph as JSON over a
WebSocket, and the backend is its client through `roslibpy`
(`website/backend/robot_client.py`). Commands are ROS service calls, so each
gets an answer; state is a topic subscription. One rosbridge serves every
robot: each robot's interface lives under `/{robot_id}/`, and the backend knows
the robots from `ROBOT_IDS` in `constants/server.py`.

**Frontend ↔ backend is unchanged**: HTTP for commands, Socket.IO for state.

| Direction | Over | Name | Payload | Implemented by |
|---|---|---|---|---|
| frontend → backend | HTTP | `POST /api/mission/start` | `{ robots }`, empty = every robot in `ROBOT_IDS` | `api_routes.py` |
| frontend → backend | HTTP | `POST /api/mission/stop` | `{ robots }`, empty = every robot in `ROBOT_IDS` | `api_routes.py` |
| frontend → backend | HTTP | `POST /api/robots/:id/identify` | none → `{ id, accepted, message }` | `api_routes.py` |
| frontend → backend | HTTP | `GET /api/missions?limit=&sort=&order=` | none → `{ missions, total }` | `api_routes.py` |
| frontend → backend | HTTP | `GET /api/missions/:id/logs` | none → `{ id, startedAt, events, distances, duration, robots, status }` | `api_routes.py` |
| frontend → backend | HTTP | `GET /api/missions/:id/map` | none → `{ image, width, height, resolution, origin }` | `api_routes.py` |
| frontend → backend | HTTP | `GET`, `POST`, `DELETE /api/obstacles` | see Obstacles above | `api_routes.py` |
| backend → robot | rosbridge service | `/spawn_obstacle`, `/remove_obstacle` | `go2_msgs/srv/SpawnObstacle`, `RemoveObstacle` | `robot_client.py` → `obstacle_bridge.cpp` |
| backend → frontend | Socket.IO | `obstacles_update` | `[obstacle, …]` | `socket_events.py` → `robot-socket.service.ts` |
| backend → frontend | Socket.IO | `missions_update` | none | `socket_events.py` → `robot-socket.service.ts` |
| robot → backend | rosbridge topic | `/{robot_id}/safety_alert` | `go2_msgs/msg/SafetyAlert` `{ robot_id, cause, stamp, distance, has_position, x, y }` | `cliff_guard_node.cpp`, `go2_state_manager/src/fall.cpp` → `robot_client.py` |
| backend → frontend | Socket.IO | `safety_alert` | `{ id, robot, cause, at, distance, position }` | `socket_events.py` → `robot-socket.service.ts` |
| frontend → backend | HTTP | `GET /api/alerts?limit=` | none → `{ alerts, total }` | `api_routes.py` |
| backend → robot | rosbridge service | `/{robot_id}/start_mission` | `go2_msgs/srv/StartMission` `{ robot_id, algorithm_id }` → `{ success, message }` | `robot_client.py` → `node_controller.cpp` |
| backend → robot | rosbridge service | `/{robot_id}/stop_mission` | `go2_msgs/srv/StopMission` `{ robot_id }` → `{ success, message }` | `robot_client.py` → `node_controller.cpp` |
| backend → robot | rosbridge service | `/{robot_id}/identify` | `go2_msgs/srv/SelfIdentify` `{ robot_id }` → `{ success, message }` | `robot_client.py` → `node_controller.cpp` |
| robot → backend | rosbridge topic | `/{robot_id}/robot_state` | `go2_msgs/msg/RobotState` | `node_controller.cpp` → `robot_client.py` |
| backend → frontend | Socket.IO | `state_update` | `{ id, state, reason? }` | `socket_events.py` → `robot-socket.service.ts` |
| frontend → backend | HTTP | `POST`, `DELETE /api/robots/:id/trajectory` | see Robots above | `api_routes.py` |
| frontend → backend | HTTP | `GET`, `PUT`, `DELETE /api/geofence` | see Safety zone above | `api_routes.py` |
| backend → robot | rosbridge service | `/{robot_id}/set_geofence` | `go2_msgs/srv/SetGeofence` `{ robot_id, vertices, validate_only }` → `{ success, message }` | `robot_client.py` → `go2_state_manager/src/geofence.cpp` |
| backend → frontend | Socket.IO | `geofence_update` | `{ zone }` | `socket_events.py` → `robot-socket.service.ts` |
| backend → frontend | Socket.IO | `slope_update` | `{ id, slope }` | `socket_events.py` → `robot-socket.service.ts` |
| backend → robot | rosbridge service | `/{robot_id}/follow_trajectory` | `go2_msgs/srv/FollowTrajectory` `{ robot_id, waypoints }` → `{ success, message }` | `robot_client.py` → `state_manager_node.cpp` |
| robot → backend | rosbridge topic | `/{robot_id}/trajectory_status` | `go2_msgs/msg/TrajectoryStatus`, 2 Hz | `state_manager_node.cpp` → `robot_client.py` |
| backend → robot | rosbridge topic | `/{robot_id}/heartbeat` | `std_msgs/msg/Empty`, 1 Hz | `robot_client.py` → `go2_state_manager/src/fallback_service.cpp` |
| backend → frontend | Socket.IO | `trajectory_update` | `{ id, status, waypointIndex, waypointCount, waypoints, message, patrol, lap, mode }`, on change; `status` is `RUNNING`, `SUCCEEDED`, `BLOCKED` or `CANCELED`; `patrol` and `lap` (from 1) during a patrol | `socket_events.py` → `robot-socket.service.ts` |
| frontend → backend | HTTP | `GET /api/patrol`, `GET /api/patrol/checkpoints`, `POST /api/patrol/start`, `POST /api/patrol/stop` | see Patrol above | `api_routes.py` |
| frontend → backend | HTTP | `GET /api/missions/:id/snapshots`, `GET /api/missions/:id/snapshots/:snapshotId/image` | see Patrol above | `api_routes.py` |
| backend → robot | rosbridge service | `/{robot_id}/start_patrol` | `go2_msgs/srv/StartPatrol` `{ robot_id, checkpoints }` → `{ success, message }` | `robot_client.py` → `go2_state_manager/src/patrol.cpp` |
| robot → backend | rosbridge topic | `/{robot_id}/patrol_snapshot` | `go2_msgs/msg/PatrolSnapshot` | `go2_state_manager/src/patrol.cpp` → `robot_client.py` |
| backend → frontend | Socket.IO | `patrol_snapshot` | `snapshot`, see Patrol above | `socket_events.py` → `robot-socket.service.ts` |
| frontend → backend | HTTP | `POST /api/command/interpret`, `POST /api/command/execute` | see Natural-language commands above | `api_routes.py` |
| backend → frontend | Socket.IO | `command_progress` | `{ step, status, message }` for each step (`running`, then `done`, `failed` or `cancelled`), then once with `step: null` for the plan (`finished`, `failed` or `cancelled`) | `command_executor.py` → `robot-socket.service.ts` |

Each robot is sent the command in turn, and the body carries one result per
robot, `results: { "<robot_id>": { accepted, message } }`. The status sums them up:

| Robots | Status | Body |
|---|---|---|
| at least one accepted | `200` | `{ status: "moving" \| "stopped", robots, algorithmId, results }` |
| none accepted (unknown robot, unknown algorithm, mission already running) | `409` | `{ status: "error", robots, results }` |
| none reachable, or none answered in time (75 s for start, 5 s for stop) | `503` | `{ status: "error", robots, results }` |

`algorithmId` is only in the start route's body.

`200` on start means launched: the robot answers only once its joint controller
(and Nav2, if the algorithm uses it) is ready and the algorithm is running, up to
60 s. Meanwhile it reports `STARTING`, and the dashboard locks robot selection
and offers only "Terminer la mission". A stop during that wait cancels the start,
which then answers `409`.

`algorithmId` names which algorithm the robot launches. It is not in the target
contract above because the dashboard does not choose one yet; the backend sets
it from `DEFAULT_ALGORITHM_ID` in `constants/mission.py`, and the robot resolves
it through `go2_controller/algorithms.hpp`.

`state` uses the `RobotState` values from Conventions.

Missions are stored by `mission_logger.py` in a TinyDB database,
`data/missions.json`, one document per mission: its start date and the state
changes of the robots that accepted `POST /api/mission/start`, counted from the
request, because a robot can report its first states before its answer arrives. A
robot leaves the mission when it reports `IDLE` or `ERROR`, whether it was stopped
or finished on its own, and recording ends once the last one has. `OFFLINE` does
not count: the link can come back with the robot still exploring. When recording
ends, the mission also keeps the last map the backend received on `/map`, as the
same PNG it sends in `map_update`; the "Missions" page shows it next to the
events. It keeps as well the distance each robot travelled, in metres: the
`mission_distance` of the `robot_state` message in which the robot left the
mission, which the robot's state manager sums from its odometry while it is
`EXPLORING` or `RETURNING` and resets at each start. Dates are in UTC with their
offset; the dashboard shows them in local time. `GET /api/missions` sorts by date,
duration, robots (how many, then their names) or distance. The platform R.F.12 asks
for is not stored: every mission runs in simulation for now.

While a robot is in a mission, the backend also samples its battery and the distance
it has covered since the start, every 5 s and once more when it leaves the mission,
in the mission's `telemetry` list: `{ robot, at, battery, distance }`.
That distance, used by the analyses below, is summed by the backend from the positions of
`robot_state`, apart from `mission_distance`; moves under 5 cm are
ignored, as a robot standing still reports a pose that jitters.

### Comparative analyses (R.F.16)

The "Analyses" page compares the completed missions of that database: those whose
robots have all reported `IDLE` or `ERROR`. It asks for at least five and shows the
eight most recent, with their figures in a table under two charts:

- **Vitesse d'exploration par mission** (columns, m²/min): the area of the cells
  known in the map saved at the end of the mission, free or occupied, divided by the
  time from its start to its last event. It shows how fast the fleet maps the
  environment, and which missions were slowed down, by obstacles or a lost link for
  instance.
- **Batterie selon la distance parcourue** (one line per mission): the mean battery
  of the robots of the mission against the distance they have covered together. The
  slope is the energy a metre costs: a line that falls faster is a mission that used
  more battery for the same distance. The table gives it as "Autonomie", the metres
  covered per percent of battery.
