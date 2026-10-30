import { MissionStatus } from '@app/constants/types/mission-status.type';

export const MISSION_STATUS_LABEL: Record<MissionStatus, string> = {
  [MissionStatus.Starting]: 'Démarrage',
  [MissionStatus.InProgress]: 'En cours',
  [MissionStatus.Finished]: 'Terminée',
  [MissionStatus.Failed]: 'Échouée',
};

export const MISSION_ID_LENGTH = 4;

export const BACKEND_UNREACHABLE_MESSAGE = 'échec de la connexion au backend';
