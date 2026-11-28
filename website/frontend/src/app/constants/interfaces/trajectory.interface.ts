import { ActionResult } from '@app/constants/interfaces/action-result.interface';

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

export type TrajectoryResult = ActionResult;
