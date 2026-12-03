export type ObstacleShape = 'box' | 'cylinder';

// The go2_sim_world models the backend lets the dashboard place.
export type ObstacleModel =
  | 'fire_extinguisher'
  | 'fire_extinguisher_large'
  | 'construction_cone'
  | 'construction_cone_small'
  | 'cardboard_box'
  | 'cardboard_box_cube'
  | 'cardboard_box_tall'
  | 'chair_wood'
  | 'chair_red'
  | 'traffic_barrel'
  | 'trash_bin';

export interface ObstacleModelChoice {
  model: ObstacleModel;
  label: string;
  // Whether the semantic map should report it: a look-alike should not be.
  ofInterest: boolean;
}

// With a model, the shape, colour and sizes do not apply.
export interface ObstacleDraft {
  model: ObstacleModel | null;
  shape: ObstacleShape;
  color: string;
  size: number;
  height: number;
  force: boolean;
}

// x and y in metres, in the map's frame.
export interface Obstacle {
  name: string;
  model?: ObstacleModel;
  shape: ObstacleShape;
  color: string;
  size: number;
  height: number;
  x: number;
  y: number;
}
