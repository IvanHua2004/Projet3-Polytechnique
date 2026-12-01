import { TrajectoryMode } from '@app/constants/interfaces/trajectory.interface';

export const MAX_WAYPOINTS = 50;
export const TRAJECTORY_PATH = 'trajectory';
export const PATHS_PATH = 'paths';
export const UNEXPLORED_WAYPOINT_MESSAGE = 'Ce point est dans une zone non découverte de la carte.';

export const TRAJECTORY_MODE_LABEL: Record<TrajectoryMode, string> = {
  [TrajectoryMode.Waypoints]: 'Par points de passage',
  [TrajectoryMode.Destination]: 'Par destination',
};
