import { ContractState } from '@app/constants/types/contract-state.type';
import { RobotStatus } from '@app/constants/types/robot-status.type';
import { Slope } from '@app/constants/types/slope.type';

export const ROBOT_STATUS_LABEL: Record<RobotStatus, string> = {
  [RobotStatus.NotReady]: 'Pas prêt',
  [RobotStatus.Online]: 'En ligne',
  [RobotStatus.Starting]: 'Démarrage de la mission',
  [RobotStatus.Mission]: 'En mission',
  [RobotStatus.Moving]: 'En déplacement',
  [RobotStatus.Returning]: 'Retour à la base',
  [RobotStatus.Maintenance]: 'Maintenance',
  [RobotStatus.Offline]: 'Hors ligne',
  [RobotStatus.Identifying]: 'En identification',
  [RobotStatus.Error]: 'Erreur',
};

export const SLOPE_LABEL: Record<Slope, string> = {
  [Slope.Flat]: '',
  [Slope.Up]: 'Pente montante',
  [Slope.Down]: 'Pente descendante',
};

export const SELECTABLE_STATUSES: RobotStatus[] = [
  RobotStatus.Online,
  RobotStatus.Mission,
  RobotStatus.Identifying,
];

export const LEGEND_STATUSES: RobotStatus[] = [
  RobotStatus.NotReady,
  RobotStatus.Online,
  RobotStatus.Mission,
  RobotStatus.Moving,
  RobotStatus.Returning,
  RobotStatus.Maintenance,
  RobotStatus.Offline,
];

// While any robot is in one of these, no robot can be selected.
export const MISSION_STATUSES: RobotStatus[] = [RobotStatus.Starting, RobotStatus.Mission];

export const STATUS_FOR_STATE = new Map<ContractState, RobotStatus>([
  [ContractState.NotReady, RobotStatus.NotReady],
  [ContractState.Idle, RobotStatus.Online],
  [ContractState.Starting, RobotStatus.Starting],
  [ContractState.Exploring, RobotStatus.Mission],
  [ContractState.Identifying, RobotStatus.Identifying],
  [ContractState.Returning, RobotStatus.Returning],
  [ContractState.Navigating, RobotStatus.Mission],
  [ContractState.Error, RobotStatus.Maintenance],
  [ContractState.Offline, RobotStatus.Offline],
]);

export const POSITION_FORMAT = '1.2-2';
export const DEGREES_PER_HALF_TURN = 180;
export const DEGREES_PER_RADIAN = DEGREES_PER_HALF_TURN / Math.PI;

export const BASE_THRESHOLD = 30;
export const LOW_BATTERY_THRESHOLD_PRESET = 20;
export const HIGH_BATTERY_THRESHOLD_PRESET = 50;
export const LOW_BATTERY_THRESHOLD_WARNING = 15;
export const BATTERY_THRESHOLD_PRESETS: readonly number[] = [
  LOW_BATTERY_THRESHOLD_PRESET,
  BASE_THRESHOLD,
  HIGH_BATTERY_THRESHOLD_PRESET,
];
export const MAX_BATTERY = 100;
