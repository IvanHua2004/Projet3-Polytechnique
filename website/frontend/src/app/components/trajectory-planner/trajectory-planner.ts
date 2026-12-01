import { frenchDecimal } from '@app/utils/decimal';
import { Component, computed, inject } from '@angular/core';
import { ROBOT_STATUS_LABEL } from '@app/constants/const/robot.const';
import { TRAJECTORY_MODE_LABEL } from '@app/constants/const/trajectory.const';
import { RobotStat } from '@app/constants/interfaces/robot-stat.interface';
import {
  CandidatePath,
  TrajectoryMode,
  TrajectoryStatus,
} from '@app/constants/interfaces/trajectory.interface';
import { RobotDataService } from '@app/services/robot-data.service';
import { TrajectoryService } from '@app/services/trajectory.service';

@Component({
  selector: 'app-trajectory-planner',
  templateUrl: './trajectory-planner.html',
  styleUrl: './trajectory-planner.scss',
})
export class TrajectoryPlanner {
  private readonly trajectoryData = inject(TrajectoryService);

  protected readonly robots = inject(RobotDataService).all;
  protected readonly plannedRobotId = this.trajectoryData.plannedRobotId;
  protected readonly draft = this.trajectoryData.draft;
  protected readonly sending = this.trajectoryData.sending;
  protected readonly results = this.trajectoryData.results;
  protected readonly maxWaypoints = this.trajectoryData.maxWaypoints;
  protected readonly statusLabel = ROBOT_STATUS_LABEL;
  protected readonly decimal = frenchDecimal;
  protected readonly trajectoryStatus = TrajectoryStatus;
  protected readonly trajectoryMode = TrajectoryMode;
  protected readonly modes = [TrajectoryMode.Waypoints, TrajectoryMode.Destination];
  protected readonly modeLabel = TRAJECTORY_MODE_LABEL;
  protected readonly mode = this.trajectoryData.mode;
  protected readonly destination = this.trajectoryData.destination;
  protected readonly candidates = this.trajectoryData.candidates;
  protected readonly chosenPathId = this.trajectoryData.chosenPathId;
  protected readonly chosenPath = this.trajectoryData.chosenPath;
  protected readonly computing = this.trajectoryData.computing;

  protected readonly plannedRobot = computed(() =>
    this.robots().find((robot) => robot.id === this.plannedRobotId()),
  );

  protected readonly active = computed(() => {
    const robotId = this.plannedRobotId();
    return robotId === null ? undefined : this.trajectoryData.trajectoryOf(robotId);
  });

  protected readonly running = computed(() => this.active()?.status === TrajectoryStatus.Running);

  protected readonly canSend = computed(
    () => this.isAvailable(this.plannedRobot()) && this.draft().length > 0 && !this.sending(),
  );

  protected readonly canExecute = computed(
    () =>
      this.isAvailable(this.plannedRobot()) && this.chosenPath() !== undefined && !this.sending(),
  );

  protected pathNumber(path: CandidatePath): number {
    return this.candidates().indexOf(path) + 1;
  }

  protected setMode(mode: TrajectoryMode): void {
    this.trajectoryData.setMode(mode);
  }

  protected choosePath(path: CandidatePath): void {
    this.trajectoryData.choosePath(path.id);
  }

  protected clearCandidates(): void {
    this.trajectoryData.clearCandidates();
  }

  protected inMission(robot: RobotStat | undefined): boolean {
    return this.trajectoryData.inMission(robot);
  }

  protected isAvailable(robot: RobotStat | undefined): boolean {
    return this.trajectoryData.canReceive(robot);
  }

  protected select(robot: RobotStat): void {
    this.trajectoryData.selectRobot(robot.id);
  }

  protected remove(index: number): void {
    this.trajectoryData.removeWaypoint(index);
  }

  protected removeLast(): void {
    this.trajectoryData.removeLastWaypoint();
  }

  protected clear(): void {
    this.trajectoryData.clearDraft();
  }

  protected send(): void {
    this.trajectoryData.send();
  }

  protected stop(robotId: string): void {
    this.trajectoryData.cancel(robotId);
  }
}
