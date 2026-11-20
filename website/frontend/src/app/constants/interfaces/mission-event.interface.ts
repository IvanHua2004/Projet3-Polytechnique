import { MissionEventName } from '@app/constants/types/mission-event-name.type';

export interface MissionEvent {
  robot: string;
  event: MissionEventName;
  at: string;
  // Why a robot went to ERROR.
  reason?: string;
  // Where an alert's hazard is in the map, in metres.
  position?: { x: number; y: number };
}
