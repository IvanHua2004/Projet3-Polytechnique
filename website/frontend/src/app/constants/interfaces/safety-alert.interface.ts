import { SafetyCause } from '@app/constants/types/safety-cause.type';

export interface SafetyAlert {
  id: number;
  robot: string;
  cause: SafetyCause;
  // When the backend received it, ISO 8601 with its offset.
  at: string;
  // From the robot's centre to the hazard, in metres; 0 when the cause has none.
  distance: number;
  // Where the hazard is in the map, in metres: the edge of the drop, or where the robot fell.
  position: { x: number; y: number } | null;
}
