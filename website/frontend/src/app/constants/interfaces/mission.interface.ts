import { MissionStatus } from '@app/constants/types/mission-status.type';

export interface Mission {
  id: string;
  name: string;
  robots: string[];
  status: MissionStatus;
  distance: number | null;
}
