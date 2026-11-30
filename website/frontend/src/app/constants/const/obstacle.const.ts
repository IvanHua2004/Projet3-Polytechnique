import {
  ObstacleDraft,
  ObstacleModel,
  ObstacleModelChoice,
  ObstacleShape,
} from '@app/constants/interfaces/obstacle.interface';

export const OBSTACLE_SHAPE_LABEL: Record<ObstacleShape, string> = {
  box: 'Boîte',
  cylinder: 'Cylindre',
};

// Metres, as the backend accepts them.
export const OBSTACLE_SIZE_RANGE = { min: 0.2, max: 2, step: 0.1 };
export const OBSTACLE_HEIGHT_RANGE = { min: 0.3, max: 2, step: 0.1 };

export const OBSTACLE_MODELS: readonly ObstacleModelChoice[] = [
  { model: 'fire_extinguisher', label: 'Extincteur (0,43 m)', ofInterest: true },
  { model: 'fire_extinguisher_large', label: 'Extincteur (0,60 m)', ofInterest: true },
  { model: 'construction_cone', label: 'Cône (1,09 m)', ofInterest: true },
  { model: 'construction_cone_small', label: 'Cône (0,76 m)', ofInterest: true },
  { model: 'cardboard_box', label: 'Boîte en carton (1 × 0,8 m)', ofInterest: true },
  { model: 'cardboard_box_cube', label: 'Boîte en carton (cube 0,5 m)', ofInterest: true },
  { model: 'cardboard_box_tall', label: 'Boîte en carton (haute 0,9 m)', ofInterest: true },
  { model: 'chair_wood', label: 'Chaise en bois', ofInterest: false },
  { model: 'chair_red', label: 'Chaise rouge', ofInterest: false },
  { model: 'traffic_barrel', label: 'Baril de signalisation', ofInterest: false },
  { model: 'trash_bin', label: 'Poubelle bleue', ofInterest: false },
];

export const OBSTACLE_MODEL_LABEL = new Map<ObstacleModel, string>(
  OBSTACLE_MODELS.map((choice) => [choice.model, choice.label]),
);

export const DEFAULT_OBSTACLE_DRAFT: ObstacleDraft = {
  model: null,
  shape: 'box',
  color: '#e6661a',
  size: 0.5,
  height: 1,
  force: false,
};

export const OBSTACLE_DRAG_TYPE = 'application/x-go2-obstacle';
