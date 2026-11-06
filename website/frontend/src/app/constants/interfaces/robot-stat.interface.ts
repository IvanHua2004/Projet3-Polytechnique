import { MapMarker } from '@app/constants/interfaces/map-marker.interface';
import { RobotPosition } from '@app/constants/interfaces/robot-position.interface';
import { RobotStatus } from '@app/constants/types/robot-status.type';

export interface RobotStat {
  id: string;
  name: string;
  status: RobotStatus;
  battery: number;
  distanceToHome: number | null;
  zone: string;
  mission: string | null;
  timeRemainingMin: number | null;
  position: RobotPosition | null;
  obstacles: MapMarker[];
}
