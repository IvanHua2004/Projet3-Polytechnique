export type ObstacleShape = 'box' | 'cylinder';

export interface ObstacleDraft {
  shape: ObstacleShape;
  color: string;
  size: number;
  height: number;
  force: boolean;
}

// x and y in metres, in the map's frame.
export interface Obstacle {
  name: string;
  shape: ObstacleShape;
  color: string;
  size: number;
  height: number;
  x: number;
  y: number;
}
