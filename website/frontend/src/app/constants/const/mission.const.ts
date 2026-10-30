import { MissionLimitOption } from '@app/constants/interfaces/mission-limit-option.interface';
import { Mission } from '@app/constants/interfaces/mission.interface';
import { MissionStatus } from '@app/constants/types/mission-status.type';

export const MISSION_STATUS_LABEL: Record<MissionStatus, string> = {
  [MissionStatus.InProgress]: 'En cours',
  [MissionStatus.Pending]: 'En attente',
  [MissionStatus.Planned]: 'Planifiée',
  [MissionStatus.Priority]: 'Prioritaire',
};

export const MISSION_ID_LENGTH = 4;

export const BACKEND_UNREACHABLE_MESSAGE = 'échec de la connexion au backend';

export const MISSION_LIMIT_OPTIONS: MissionLimitOption[] = [
  { label: '10', limit: 10 },
  { label: '50', limit: 50 },
  { label: '100', limit: 100 },
  { label: 'Toutes', limit: null },
];

export const MISSION_DAY_FORMAT = 'yyyy-MM-dd';
export const MISSION_TIME_FORMAT = 'HH:mm:ss';
export const EVENT_TIME_FORMAT = "yyyy-MM-dd'T'HH:mm:ss";

export const INITIAL_MISSIONS: Mission[] = [
  { id: '0001', name: 'Patrol Zone A - Secteur Nord', robots: ['Alpha-01'], status: MissionStatus.InProgress, progress: 72 },
  { id: '0002', name: 'Transport colis B3 → Dock 7', robots: ['Beta-02'], status: MissionStatus.InProgress, progress: 45 },
  { id: '0003', name: 'Inspection capteurs Zone C', robots: [], status: MissionStatus.Pending, progress: null },
  { id: '0004', name: 'Recharge automatique Bay 2', robots: ['Gamma-03'], status: MissionStatus.Planned, progress: null },
  { id: '0005', name: 'Scan thermique Bâtiment A', robots: [], status: MissionStatus.Pending, progress: null },
  { id: '0006', name: 'Livraison urgente Dock 12', robots: [], status: MissionStatus.Priority, progress: null },
];
