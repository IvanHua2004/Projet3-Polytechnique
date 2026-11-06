import { Injectable, effect, inject, signal, untracked } from '@angular/core';
import { MISSION_ID_LENGTH } from '@app/constants/const/mission.const';
import { Mission } from '@app/constants/interfaces/mission.interface';
import { MissionStatus } from '@app/constants/types/mission-status.type';
import { RobotDataService } from '@app/services/robot-data.service';

@Injectable({ providedIn: 'root' })
export class MissionDataService {
  private readonly robotData = inject(RobotDataService);
  private readonly missions = signal<Mission[]>([]);
  // The mission launched from this dashboard that has not ended yet.
  private readonly currentId = signal<string | null>(null);

  readonly all = this.missions.asReadonly();

  constructor() {
    // A mission is over once its robots leave their mission states, whoever stopped them.
    let wasRunning = false;
    effect(() => {
      const running = this.robotData.missionInProgress();
      if (wasRunning && !running) {
        untracked(() => this.end(MissionStatus.Finished));
      }
      wasRunning = running;
    });
  }

  start(robotNames: string[]): void {
    const id = String(this.missions().length + 1).padStart(MISSION_ID_LENGTH, '0');
    const mission: Mission = {
      id,
      name: `Mission commune - ${robotNames.join(' + ')}`,
      robots: robotNames,
      status: MissionStatus.Starting,
    };
    this.missions.update((current) => [...current, mission]);
    this.currentId.set(id);
  }

  markRunning(): void {
    this.setCurrentStatus(MissionStatus.InProgress);
  }

  end(status: MissionStatus.Finished | MissionStatus.Failed): void {
    this.setCurrentStatus(status);
    this.currentId.set(null);
  }

  private setCurrentStatus(status: MissionStatus): void {
    const id = this.currentId();
    this.missions.update((current) =>
      current.map((mission) => (mission.id === id ? { ...mission, status } : mission)),
    );
  }
}
