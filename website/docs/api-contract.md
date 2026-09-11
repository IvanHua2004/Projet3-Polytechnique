# API Contract

Defines the interfaces between:

- **Frontend ↔ Backend** — dashboard/UI consuming robot and mission data.
- **Robot ↔ Backend** — onboard robot client reporting state and receiving commands.

Base URL (HTTP): `http://<backend-host>:5050`
Base URL (WebSocket): `ws://<backend-host>:5050`

All request/response bodies are JSON unless noted otherwise.

---

## Conventions

### `RobotState` (enum)

| Value      | Meaning                                  |
|------------|-------------------------------------------|
| `IDLE`     | Connected, not executing a mission        |
| `MOVING`   | Actively navigating to a goal             |
| `MAPPING`  | Performing SLAM / mapping                 |
| `ERROR`    | Robot reported a fault                    |
| `OFFLINE`  | No recent heartbeat from the robot        |


### `Point`

```json
{ "x": 0.0, "y": 0.0 }
```

---

## HTTP Routes

### `/api/robots`

#### `POST /api/robots/:id/goto`

Sends the robot a path to follow.

**Request**
```json
{
  "points": [
    { "x": 1.0, "y": 2.0 },
    { "x": 3.5, "y": -1.2 }
  ]
}
```

**Response `202`** — command accepted. The resulting state transition (e.g. to `MOVING`) is reported over `/ws/robots`, not in this response.
```json
{ "id": "robot-1", "status": "accepted" }
```

---

### `/api/missions`

#### `POST /api/missions/start`

Starts a new mission.

**Response `200`**
```json
{ "missionId": "mission-123", "status": "started" }
```

#### `POST /api/missions/end`

Ends the active mission.

**Response `200`**
```json
{ "missionId": "mission-123", "status": "ended" }
```

#### `POST /api/missions/save`

Persists a completed mission's summary.

**Request**
```json
{
  "date": "2026-09-11",
  "time": "14:30:00",
  "duration": 1234,
  "robots": ["robot-1", "robot-2"],
  "platform": "web",
  "distance": 42.7
}
```

| Field      | Type       | Notes                                  |
|------------|------------|------------------------------------------|
| `date`     | `string`   | ISO 8601 date (`YYYY-MM-DD`)             |
| `time`     | `string`   | ISO 8601 time (`HH:MM:SS`)               |
| `duration` | `number`   | Seconds                                  |
| `robots`   | `string[]` | Robot IDs that took part in the mission  |
| `platform` | `string`   | Originating platform (e.g. `web`, `sim`) |
| `distance` | `number`   | Total distance traveled (meters)         |

**Response `201`**
```json
{ "missionId": "mission-123", "status": "saved" }
```

#### `GET /api/missions/analysis`

Returns aggregated analysis data across saved missions.

**Response `200`** — shape TBD, sketch below pending analysis requirements:
```json
{
  "missions": [
    {
      "missionId": "mission-123",
      "date": "2026-09-11",
      "duration": 1234,
      "distance": 42.7
    }
  ]
}
```

---

## WebSocket Routes

> **Draft.** No websocket behavior was specified yet; the routes below are a proposed starting contract for live updates, to be confirmed before implementation.

Frontend ↔ backend live data is split into two channels: a lightweight multiplexed feed for state/battery/position, and a separate channel for map data since map frames are larger and bursty and shouldn't share backpressure with the small, frequent robot updates.

### Frontend ↔ Backend — `/ws/robots`

Frontend opens one connection to receive live state, battery, and position updates for all robots during a mission. Messages are multiplexed by `type`; the `id` field identifies which robot a message is about.

**Server → Client** (pushed on every state change)
```json
{ "type": "state_update", "id": "robot-1", "state": "MOVING" }
```

**Server → Client** (pushed on every battery change)
```json
{ "type": "battery_update", "id": "robot-1", "battery": 87 }
```

**Server → Client** (pushed on every position change)
```json
{ "type": "position_update", "id": "robot-1", "position": { "x": 1.2, "y": 0.4 } }
```

### Frontend ↔ Backend — `/ws/map`

Pushes map updates as the robot(s) build/update the map (SLAM). One shared map per mission, not per-robot.

**Server → Client** — shape TBD, sketch below pending mapping requirements:
```json
{ "type": "map_update", "data": "<encoded occupancy grid or delta>" }
```

### Robot ↔ Backend — `/ws/robots/:id`

Robot opens a connection on boot to stream telemetry and receive its current state.

**Client (robot) → Server** (telemetry, sent periodically)
```json
{
  "type": "telemetry",
  "state": "MOVING",
  "position": { "x": 1.2, "y": 0.4 },
  "battery": 87
}
```