import { MissionSummary } from '@app/constants/interfaces/mission-summary.interface';

export interface MissionList {
  missions: MissionSummary[];
  // Every mission recorded, not only the ones in missions.
  total: number;
}
