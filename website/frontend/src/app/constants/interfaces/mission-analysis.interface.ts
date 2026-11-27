import { BatteryPoint } from '@app/constants/interfaces/battery-point.interface';

export interface MissionAnalysis {
  id: number;
  startedAt: string;
  durationSec: number;
  robots: string[];
  // null: the mission ended before the robots sent a map.
  exploredAreaM2: number | null;
  // null, as batteryUsed, for a mission recorded before the battery and the distance were.
  distanceM: number | null;
  batteryUsed: number | null;
  batteryCurve: BatteryPoint[];
}
