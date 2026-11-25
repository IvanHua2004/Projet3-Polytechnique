import { MissionStatus } from '@app/constants/types/mission-status.type';

export interface MissionSummary {
  id: number;
  startedAt: string;
  eventCount: number;
  distance: number | null;
  duration: number | null;
  robots: string[];
  status: MissionStatus;
}
