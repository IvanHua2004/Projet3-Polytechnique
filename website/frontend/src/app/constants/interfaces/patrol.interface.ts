import { MissionCommandResult } from '@app/constants/interfaces/mission-command-result.interface';
import { Waypoint } from '@app/constants/interfaces/trajectory.interface';

// A photo a robot took at one of its checkpoints, once it had stood still there (R.F.29).
export interface PatrolSnapshot {
  id: number;
  missionId: number;
  robot: string;
  // From 0, like a trajectory's waypointIndex.
  checkpoint: number;
  checkpointCount: number;
  // From 1.
  lap: number;
  at: string;
  position: Waypoint;
  hasImage: boolean;
  // Where to fetch the picture, or null when the camera sent none.
  image: string | null;
}

// The running patrol, or the last one.
export interface Patrol {
  id: number;
  startedAt: string;
  running: boolean;
  robots: string[];
  checkpoints: Record<string, Waypoint[]>;
  snapshots: PatrolSnapshot[];
}

export interface PatrolCommandResponse {
  results?: Record<string, MissionCommandResult>;
  message?: string;
}
