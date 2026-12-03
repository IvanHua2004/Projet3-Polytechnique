import { ContractState } from '@app/constants/types/contract-state.type';
import { Slope } from '@app/constants/types/slope.type';

// What a robot reported in one round of the 1 Hz debug log (R.C.1).
export interface DebugLogSample {
  at: string;
  robot: string;
  state: ContractState;
  battery: number | null;
  // In the map frame, in metres, yaw in radians; null while the robot has no pose.
  position: { x: number; y: number; yaw: number } | null;
  missionDistance: number | null;
  distanceToHome: number | null;
  slope: Slope;
  // The manual trajectory or patrol the robot is on, null when none.
  trajectory: { status: string; patrol: boolean; waypoint: number; waypointCount: number } | null;
  reason: string;
  // Seconds since the robot's last robot_state: it grows while the robot is offline.
  silentFor: number;
}

export interface DebugLog {
  id: number;
  periodSec: number;
  samples: DebugLogSample[];
}

// A report as the event log lists it: transition when its robot's state changed since its previous report.
export interface DebugLogRow {
  sample: DebugLogSample;
  transition: boolean;
}

// One round of the 1 Hz log, sent live for each running mission it was saved in.
export interface DebugLogUpdate {
  missionId: number;
  samples: DebugLogSample[];
}
