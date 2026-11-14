import { MissionEvent } from '@app/constants/interfaces/mission-event.interface';

export interface RobotTimeline {
  robot: string;
  events: MissionEvent[];
}
