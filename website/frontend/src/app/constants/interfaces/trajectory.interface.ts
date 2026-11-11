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

export interface TrajectoryUpdate {
  id: string;
  status: TrajectoryStatus;
  waypointIndex: number;
  waypointCount: number;
  waypoints: Waypoint[];
  message: string;
}

export interface TrajectoryResult {
  ok: boolean;
  message: string;
}
