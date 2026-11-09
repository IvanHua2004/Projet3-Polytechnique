export interface RobotPosition {
  id: string;
  x: number;
  y: number;
  yaw: number;
  distanceToHome?: number | null;
}
