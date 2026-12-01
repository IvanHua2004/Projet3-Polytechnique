import { Slope } from '@app/constants/types/slope.type';

export interface RobotPosition {
  id: string;
  x: number;
  y: number;
  yaw: number;
  distanceToHome?: number | null;
  slope?: Slope;
}
