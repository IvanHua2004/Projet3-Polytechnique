import { Injectable, signal } from '@angular/core';
import { INITIAL_MISSIONS, MISSION_ID_LENGTH } from '@app/constants/const/mission.const';
import { Mission } from '@app/constants/interfaces/mission.interface';
import { MissionStatus } from '@app/constants/types/mission-status.type';

@Injectable({ providedIn: 'root' })
export class MissionDataService {
  private readonly missions = signal<Mission[]>(INITIAL_MISSIONS);

  readonly all = this.missions.asReadonly();

  addMission(robotNames: string[]): Mission {
    const id = String(this.missions().length + 1).padStart(MISSION_ID_LENGTH, '0');
    const mission: Mission = {
      id,
      name: `Mission commune - ${robotNames.join(' + ')}`,
      robots: robotNames,
      status: MissionStatus.InProgress,
      progress: 0,
    };
    this.missions.update((current) => [...current, mission]);
    return mission;
  }
}
