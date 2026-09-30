# API Contract

Interfaces between:
- **Frontend ↔ Backend** — Angular dashboard consuming robot/mission data.
- **Robot ↔ Backend** — onboard client (sim or physical) reporting state and receiving mission commands. WebSocket only — no HTTP on this side.

Base URL (HTTP): `http://<backend-host>:5050`
Base URL (WebSocket): `ws://<backend-host>:5050`

All bodies are JSON unless noted.

---

## Conventions

### `RobotState`

| Value | Meaning |
|---|---|
| `IDLE` | Connected, no mission running |
| `EXPLORING` | Mission in progress |
| `IDENTIFYING` | Identifying itself |
| `RETURNING` | Heading back to start position |
| `ERROR` | Robot reported a fault |
| `OFFLINE` | No recent heartbeat |

### `Point`
```json
{ "x": 0.0, "y": 0.0 }
```

---

## HTTP Routes (Frontend ↔ Backend)

### Robots

| Method | Path | Description |
|---|---|---|
| GET | `/api/robots` | List connected robots with state/battery |
| POST | `/api/robots/:id/identify` | Trigger a visible identify reaction, <3s (R.F.1) |
| POST | `/api/robots/:id/goto` | Send a waypoint path to follow (R.F.13) |
| GET | `/api/robots/:id/paths` | Get ≥3 candidate paths to a destination (R.F.14) |
| POST | `/api/robots/:id/geofence` | Set a rectangular zone, min 4 m² (R.F.19) |

```jsonc
// POST goto
{ "points": [{ "x": 1.0, "y": 2.0 }, { "x": 3.5, "y": -1.2 }] }
// → 202 { "id": "robot-1", "status": "accepted" }

// GET paths?x=1&y=2
// → 200 { "paths": [{ "id": "path-a", "points": [{ "x": 1, "y": 2 }] }, ...] }

// POST geofence
{ "min": { "x": 0, "y": 0 }, "max": { "x": 3, "y": 2 } }
```

### Missions

| Method | Path | Description |
|---|---|---|
| POST | `/api/missions/start` | Start a new mission |
| POST | `/api/missions/end` | End the active mission |
| POST | `/api/missions/return-to-base` | Send every active robot back to start (R.F.6) |
| POST | `/api/missions/save` | Persist a completed mission's summary |
| GET | `/api/missions` | List past missions, sortable by any saved attribute (R.F.12) |
| GET | `/api/missions/:id` | Mission detail |
| GET | `/api/missions/:id/logs` | Debug log, on demand only (R.C.1) |
| GET | `/api/missions/:id/map` | Saved map, for replay (R.F.8, R.F.17) |
| GET | `/api/missions/analysis` | Aggregated analysis across missions (R.F.16, shape TBD) |

```jsonc
// POST save
{
  "date": "2026-09-11", "time": "14:30:00", "duration": 1234,
  "robots": ["robot-1", "robot-2"], "platform": "web", "distance": 42.7
}
// → 201 { "missionId": "mission-123", "status": "saved" }
```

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
| `state_update` | `{ id, state }` | On every state change |
| `battery_update` | `{ id, battery }` | On every battery change |
| `position_update` | `{ id, position }` | On every position change |
| `obstacle_added` | `{ position }` | Only if implementing R.F.18 |

### `/ws/map`
One shared map per mission (not per-robot).

| Type | Payload | Notes |
|---|---|---|
| `map_update` | `{ data }` | Encoded occupancy grid or delta — shape TBD |

---

## WebSocket Routes (Robot ↔ Backend) — `/ws/robots/:id`

Every mission command travels here — there is no HTTP side for the robot.

**Client (robot) → Server**

| Type | Payload | Notes |
|---|---|---|
| `register` | `{ id, platform }` | Sent once on connect |
| `telemetry` | `{ state, position, battery, sensors }` | Periodic, ≥1Hz. `sensors` (e.g. distances) feeds the R.C.1 log |
| `map_update` | `{ data }` | This robot's contribution; backend merges and republishes on `/ws/map` |

**Server → Client**

| Type | Payload | Notes |
|---|---|---|
| `mission_start` | `{ missionId }` | |
| `mission_end` | — | Robot must be fully stopped in <1s (R.F.2) — treat as highest priority |
| `identify` | — | R.F.1 |
| `goto` | `{ points }` | R.F.13 |
| `return_to_base` | — | R.F.6 / auto-triggered for R.F.7 |
| `set_geofence` | `{ min, max }` | R.F.19 |
| `set_battery_threshold` | `{ value }` | R.F.7 |

---

## What is implemented today

The rest of this file is the target. This section is what actually runs, so
that anyone reading the code is not left guessing which of the two they are
looking at.

**Robot ↔ backend is rosbridge, not the per-robot WebSocket routes above.** The
robot runs `rosbridge_server` on port 9090, which exposes its ROS graph as JSON
over a WebSocket, and the backend is its client through `roslibpy`
(`website/backend/robot_client.py`). Commands are ROS service calls, so each
gets an answer; state is a topic subscription. One rosbridge serves every
robot: each robot's interface lives under `/{robot_id}/`, and the backend knows
the robots from `ROBOT_IDS` in `constants/server.py`.

**Frontend ↔ backend is unchanged**: HTTP for commands, Socket.IO for state.

| Direction | Over | Name | Payload | Implemented by |
|---|---|---|---|---|
| frontend → backend | HTTP | `POST /api/mission/start` | `{ robots }`, empty = every robot in `ROBOT_IDS` | `api_routes.py` |
| frontend → backend | HTTP | `POST /api/mission/stop` | `{ robots }`, empty = every robot in `ROBOT_IDS` | `api_routes.py` |
| backend → robot | rosbridge service | `/{robot_id}/start_mission` | `go2_msgs/srv/StartMission` `{ robot_id, algorithm_id }` → `{ success, message }` | `robot_client.py` → `node_controller.py` |
| backend → robot | rosbridge service | `/{robot_id}/stop_mission` | `go2_msgs/srv/StopMission` `{ robot_id }` → `{ success, message }` | `robot_client.py` → `node_controller.py` |
| robot → backend | rosbridge topic | `/{robot_id}/robot_state` | `go2_msgs/msg/RobotState` | `node_controller.py` → `robot_client.py` |
| backend → frontend | Socket.IO | `state_update` | `{ id, state }` | `socket_events.py` → `robot-socket.service.ts` |

Each robot is sent the command in turn, and the body carries one result per
robot, `results: { "<robot_id>": { accepted, message } }`. The status sums them up:

| Robots | Status | Body |
|---|---|---|
| at least one accepted | `200` | `{ status: "moving" \| "stopped", robots, algorithmId, results }` |
| none accepted (unknown robot, unknown algorithm, mission already running) | `409` | `{ status: "error", robots, results }` |
| none reachable, or none answered in 5 s | `503` | `{ status: "error", robots, results }` |

`algorithmId` is only in the start route's body.

`200` means accepted, not moving: the robot holds a mission until its joint
controller is active. The dashboard learns it is moving from `state_update`.

`algorithmId` names which algorithm the robot launches. It is not in the target
contract above because the dashboard does not choose one yet; the backend sets
it from `DEFAULT_ALGORITHM_ID` in `constants/mission.py`, and the robot resolves
it through `go2_controller/algorithms.py`.

`state` uses the `RobotState` values from Conventions. The robot's own message,
`go2_msgs/RobotState`, is numeric; `robot_client.py` translates the number to
the name, which is the same on both sides.
