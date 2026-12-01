import { MissionStatus } from '@app/constants/types/mission-status.type';
import { MissionEvent } from '@app/constants/interfaces/mission-event.interface';
import { SemanticObject } from '@app/constants/interfaces/semantic-object.interface';

export interface MissionLog {
  id: number;
  startedAt: string;
  events: MissionEvent[];
  distances: Record<string, number>;
  duration: number | null;
  robots: string[];
  status: MissionStatus;
  semanticObjects?: SemanticObject[];
}
