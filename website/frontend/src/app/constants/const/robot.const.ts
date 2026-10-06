import { MapMarker } from '@app/constants/interfaces/map-marker.interface';
import { ContractState } from '@app/constants/types/contract-state.type';
import { RobotStatus } from '@app/constants/types/robot-status.type';

export const ROBOT_STATUS_LABEL: Record<RobotStatus, string> = {
  [RobotStatus.NotReady]: 'Pas prêt',
  [RobotStatus.Online]: 'En ligne',
  [RobotStatus.Starting]: 'Démarrage de la mission',
  [RobotStatus.Mission]: 'En mission',
  [RobotStatus.Maintenance]: 'Maintenance',
  [RobotStatus.Offline]: 'Hors ligne',
  [RobotStatus.Identifying]: 'En identification',
  [RobotStatus.Error]: 'Erreur',
};

export const SELECTABLE_STATUSES: RobotStatus[] = [RobotStatus.Online, RobotStatus.Mission, RobotStatus.Identifying];

// While any robot is in one of these, no robot can be selected.
export const MISSION_STATUSES: RobotStatus[] = [RobotStatus.Starting, RobotStatus.Mission];

export const STATUS_FOR_STATE = new Map<ContractState, RobotStatus>([
  [ContractState.NotReady, RobotStatus.NotReady],
  [ContractState.Idle, RobotStatus.Online],
  [ContractState.Starting, RobotStatus.Starting],
  [ContractState.Exploring, RobotStatus.Mission],
  [ContractState.Identifying, RobotStatus.Identifying],
  [ContractState.Returning, RobotStatus.Mission],
  [ContractState.Error, RobotStatus.Maintenance],
  [ContractState.Offline, RobotStatus.Offline],
]);

// The backend does not report positions yet, so every robot sits at the centre of the map.
export const DEFAULT_POSITION: Omit<MapMarker, 'label'> = { x: 50, y: 50 };
