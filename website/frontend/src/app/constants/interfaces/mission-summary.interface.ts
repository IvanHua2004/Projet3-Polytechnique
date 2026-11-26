import { MissionKind } from '@app/constants/types/mission-kind.type';
import { MissionStatus } from '@app/constants/types/mission-status.type';

export interface MissionSummary {
  id: number;
  startedAt: string;
  kind: MissionKind;
  eventCount: number;
  distance: number | null;
  duration: number | null;
  robots: string[];
  status: MissionStatus;
}
