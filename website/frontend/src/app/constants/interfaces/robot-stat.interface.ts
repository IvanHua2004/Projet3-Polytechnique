import { MapMarker } from '@app/constants/interfaces/map-marker.interface';
import { RobotStatus } from '@app/constants/types/robot-status.type';

export interface RobotStat {
  id: string;
  name: string;
  status: RobotStatus;
  battery: number;
  zone: string;
  mission: string | null;
  timeRemainingMin: number | null;
  position: MapMarker;
  obstacles: MapMarker[];
}
