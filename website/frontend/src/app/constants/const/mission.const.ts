import { MissionLimitOption } from '@app/constants/interfaces/mission-limit-option.interface';
import { MissionSortOption } from '@app/constants/interfaces/mission-sort-option.interface';
import { MissionSort } from '@app/constants/types/mission-sort.type';
import { MissionKind } from '@app/constants/types/mission-kind.type';
import { MissionStatus } from '@app/constants/types/mission-status.type';

export const MISSION_STATUS_LABEL: Record<MissionStatus, string> = {
  [MissionStatus.Starting]: 'Démarrage',
  [MissionStatus.InProgress]: 'En cours',
  [MissionStatus.Finished]: 'Terminée',
  [MissionStatus.Failed]: 'Échouée',
  [MissionStatus.Interrupted]: 'Interrompue',
};

export const MISSION_KIND_LABEL: Record<MissionKind, string> = {
  [MissionKind.Exploration]: 'Exploration',
  [MissionKind.Trajectory]: 'Trajectoire manuelle',
  [MissionKind.Patrol]: 'Patrouille',
};

export const BACKEND_UNREACHABLE_MESSAGE = 'échec de la connexion au backend';

export const MISSION_LIMIT_OPTIONS: MissionLimitOption[] = [
  { label: '10', limit: 10 },
  { label: '50', limit: 50 },
  { label: '100', limit: 100 },
  { label: 'Toutes', limit: null },
];

export const MISSION_DAY_FORMAT = 'yyyy-MM-dd';
export const MISSION_SORT_OPTIONS: MissionSortOption[] = [
  { label: 'Date', sort: MissionSort.Date },
  { label: 'Durée', sort: MissionSort.Duration },
  { label: 'Robots', sort: MissionSort.Robots },
  { label: 'Distance', sort: MissionSort.Distance },
];

export const MISSION_TIME_FORMAT = 'h:mm a';
export const EVENT_TIME_FORMAT = 'h:mm:ss a';
export const SECONDS_PER_MINUTE = 60;
export const SECONDS_PER_HOUR = 3600;
export const DISTANCE_FORMAT = '1.1-1';

// A mission still recording cannot be deleted.
export const RUNNING_MISSION_STATUSES = [MissionStatus.Starting, MissionStatus.InProgress];
