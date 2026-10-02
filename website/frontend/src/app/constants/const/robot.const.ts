import { RobotStat } from '@app/constants/interfaces/robot-stat.interface';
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

export const ROBOTS: RobotStat[] = [ // A ENLEVER
  {
    id: 'go2',
    name: 'Go2',
    status: RobotStatus.Online,
    battery: 100,
    zone: 'Arène',
    mission: null,
    timeRemainingMin: null,
    position: { x: 50, y: 50, label: 'Go2' },
    obstacles: [],
  },
  {
    id: 'alpha-01',
    name: 'Alpha-01',
    status: RobotStatus.Online,
    battery: 87,
    zone: 'Zone A',
    mission: 'Patrol',
    timeRemainingMin: 10,
    position: { x: 22, y: 28, label: 'Alpha-01' },
    obstacles: [{ x: 45, y: 48, label: 'Obstacle' }],
  },
  {
    id: 'beta-02',
    name: 'Beta-02',
    status: RobotStatus.Mission,
    battery: 62,
    zone: 'Zone B',
    mission: 'Transport 03',
    timeRemainingMin: 22,
    position: { x: 72, y: 25, label: 'Beta-02' },
    obstacles: [],
  },
  {
    id: 'gamma-03',
    name: 'Gamma-03',
    status: RobotStatus.Maintenance,
    battery: 15,
    zone: 'Bay 2',
    mission: null,
    timeRemainingMin: null,
    position: { x: 68, y: 72, label: 'Gamma-03' },
    obstacles: [],
  },
  {
    id: 'delta-04',
    name: 'Delta-04',
    status: RobotStatus.Offline,
    battery: 0,
    zone: 'Dock',
    mission: null,
    timeRemainingMin: null,
    position: { x: 24, y: 75, label: 'Delta-04' },
    obstacles: [],
  },
];
