import { Component, computed, inject } from '@angular/core';
import { RouterLink } from '@angular/router';
import { RoutePath } from '@app/constants/const/navigation.const';
import { ROBOT_STATUS_LABEL } from '@app/constants/const/robot.const';
import { PatrolSnapshot } from '@app/constants/interfaces/patrol.interface';
import { RobotStat } from '@app/constants/interfaces/robot-stat.interface';
import { PatrolService } from '@app/services/patrol.service';
import { RobotDataService } from '@app/services/robot-data.service';

@Component({
  selector: 'app-patrol-planner',
  imports: [RouterLink],
  templateUrl: './patrol-planner.html',
  styleUrls: ['../trajectory-planner/trajectory-planner.scss', './patrol-planner.scss'],
})
export class PatrolPlanner {
  private readonly patrolData = inject(PatrolService);

  protected readonly robots = inject(RobotDataService).all;
  protected readonly plannedRobotId = this.patrolData.plannedRobotId;
  protected readonly draft = this.patrolData.draft;
  protected readonly sending = this.patrolData.sending;
  protected readonly results = this.patrolData.results;
  protected readonly launchable = this.patrolData.launchable;
  protected readonly running = this.patrolData.running;
  protected readonly patrol = this.patrolData.patrol;
  protected readonly minCheckpoints = this.patrolData.minCheckpoints;
  protected readonly maxCheckpoints = this.patrolData.maxCheckpoints;
  protected readonly statusLabel = ROBOT_STATUS_LABEL;
  protected readonly patrolRoute = `/${RoutePath.Patrol}`;

  protected readonly plannedRobot = computed(() =>
    this.robots().find((robot) => robot.id === this.plannedRobotId()),
  );

  // The newest photo of each robot of the running patrol.
  protected readonly lastSnapshots = computed(() => {
    const latest = new Map<string, PatrolSnapshot>();
    this.patrolData.snapshots().forEach((snapshot) => latest.set(snapshot.robot, snapshot));
    return latest;
  });

  protected isAvailable(robot: RobotStat | undefined): boolean {
    return robot !== undefined && this.patrolData.canReceive(robot.id);
  }

  // Looked up once per change of the draft or the map, rather than once per checkpoint of the list.
  protected readonly unexplored = computed(
    () => new Set(this.patrolData.unexploredOf(this.plannedRobotId())),
  );

  protected draftSize(robotId: string): number {
    return this.patrolData.draftOf(robotId).length;
  }

  protected progressOf(robotId: string) {
    return this.patrolData.progressOf(robotId);
  }

  protected select(robot: RobotStat): void {
    this.patrolData.selectRobot(robot.id);
  }

  protected remove(index: number): void {
    this.patrolData.removeCheckpoint(index);
  }

  protected removeLast(): void {
    this.patrolData.removeLastCheckpoint();
  }

  protected clear(): void {
    this.patrolData.clearDraft();
  }

  protected loadConfiguration(): void {
    this.patrolData.loadConfiguration();
  }

  protected start(): void {
    this.patrolData.start();
  }

  protected stop(): void {
    this.patrolData.stop();
  }
}
