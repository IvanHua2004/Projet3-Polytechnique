import { MapMarker } from '@app/constants/interfaces/map-marker.interface';
import { ContractState } from '@app/constants/types/contract-state.type';
import { RobotStatus } from '@app/constants/types/robot-status.type';

export const ROBOT_STATUS_LABEL: Record<RobotStatus, string> = {
  [RobotStatus.Online]: 'En ligne',
  [RobotStatus.Mission]: 'En mission',
  [RobotStatus.Maintenance]: 'Maintenance',
  [RobotStatus.Offline]: 'Hors ligne',
  [RobotStatus.Identifying]: 'En identification',
  [RobotStatus.Error]: 'Erreur',
};

export const SELECTABLE_STATUSES: RobotStatus[] = [RobotStatus.Online, RobotStatus.Mission, RobotStatus.Identifying];

export const STATUS_FOR_STATE = new Map<ContractState, RobotStatus>([
  ['IDLE', RobotStatus.Online],
  ['EXPLORING', RobotStatus.Mission],
  ['IDENTIFYING', RobotStatus.Online],
  ['RETURNING', RobotStatus.Mission],
  ['ERROR', RobotStatus.Maintenance],
  ['OFFLINE', RobotStatus.Offline],
]);

// The backend does not report positions yet, so every robot sits at the centre of the map.
export const DEFAULT_POSITION: Omit<MapMarker, 'label'> = { x: 50, y: 50 };
