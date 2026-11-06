import { MissionLimitOption } from '@app/constants/interfaces/mission-limit-option.interface';
import { MissionStatus } from '@app/constants/types/mission-status.type';

export const MISSION_STATUS_LABEL: Record<MissionStatus, string> = {
  [MissionStatus.Starting]: 'Démarrage',
  [MissionStatus.InProgress]: 'En cours',
  [MissionStatus.Finished]: 'Terminée',
  [MissionStatus.Failed]: 'Échouée',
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

