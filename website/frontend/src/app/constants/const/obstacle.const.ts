import { ObstacleDraft, ObstacleShape } from '@app/constants/interfaces/obstacle.interface';

export const OBSTACLE_SHAPE_LABEL: Record<ObstacleShape, string> = {
  box: 'Boîte',
  cylinder: 'Cylindre',
};

// Metres, as the backend accepts them.
export const OBSTACLE_SIZE_RANGE = { min: 0.2, max: 2, step: 0.1 };
export const OBSTACLE_HEIGHT_RANGE = { min: 0.3, max: 2, step: 0.1 };

export const DEFAULT_OBSTACLE_DRAFT: ObstacleDraft = {
  shape: 'box',
  color: '#e6661a',
  size: 0.5,
  height: 1,
  force: false,
};

export const OBSTACLE_DRAG_TYPE = 'application/x-go2-obstacle';
