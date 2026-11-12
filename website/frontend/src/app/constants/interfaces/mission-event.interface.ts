import { MissionEventName } from '@app/constants/types/mission-event-name.type';

export interface MissionEvent {
  robot: string;
  event: MissionEventName;
  at: string;
}
