export enum TrajectoryStatus {
  Idle = 'IDLE',
  Running = 'RUNNING',
  Succeeded = 'SUCCEEDED',
  Blocked = 'BLOCKED',
  Canceled = 'CANCELED',
}

export interface Waypoint {
  x: number;
  y: number;
}

export enum TrajectoryMode {
  Waypoints = 'WAYPOINTS',
  Destination = 'DESTINATION',
}

export interface TrajectoryUpdate {
  id: string;
  status: TrajectoryStatus;
  waypointIndex: number;
  waypointCount: number;
  waypoints: Waypoint[];
  message: string;
  mode: TrajectoryMode;
}

export interface TrajectoryResult {
  ok: boolean;
  message: string;
}

export interface CandidatePath {
  id: string;
  length: number;
  waypoints: Waypoint[];
}

export interface CandidatePathsResponse {
  id: string;
  destination: Waypoint;
  paths: CandidatePath[];
}
