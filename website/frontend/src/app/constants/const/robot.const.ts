import { RobotStat } from '@app/constants/interfaces/robot-stat.interface';
import { ContractState } from '@app/constants/types/contract-state.type';
import { RobotStatus } from '@app/constants/types/robot-status.type';

export const ROBOT_STATUS_LABEL: Record<RobotStatus, string> = {
  online: 'En ligne',
  mission: 'En mission',
  maintenance: 'Maintenance',
  offline: 'Hors ligne',
};

export const SELECTABLE_STATUSES: RobotStatus[] = ['online', 'mission'];

/**
 * The contract's six states mapped onto the four a robot card can show.
 * Keeping the translation here is what lets the robot stay unaware of what a
 * card looks like, and the cards stay unaware of the contract.
 */
export const STATUS_FOR_STATE = new Map<ContractState, RobotStatus>([
  ['IDLE', 'online'],
  ['MOVING', 'mission'],
  ['IDENTIFYING', 'online'],
  ['RETURNING', 'mission'],
  ['ERROR', 'maintenance'],
  ['OFFLINE', 'offline'],
]);

export const ROBOTS: RobotStat[] = [
  // The one real robot. Its id is go2_controller's robot_id parameter, and it
  // is the id every state_update carries, so this is the card the bridge
  // actually drives. The four below are mock data that nothing updates.
  {
    id: 'go2',
    name: 'Go2',
    status: 'online',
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
    status: 'online',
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
    status: 'mission',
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
    status: 'maintenance',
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
    status: 'offline',
    battery: 0,
    zone: 'Dock',
    mission: null,
    timeRemainingMin: null,
    position: { x: 24, y: 75, label: 'Delta-04' },
    obstacles: [],
  },
];
