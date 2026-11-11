import { MissionEvent } from '@app/constants/interfaces/mission-event.interface';

export interface MissionLog {
  id: number;
  startedAt: string;
  events: MissionEvent[];
  distances: Record<string, number>;
  duration: number | null;
  robots: string[];
}
