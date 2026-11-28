import { DecimalPipe } from '@angular/common';
import { Component, DestroyRef, computed, effect, inject, signal, untracked } from '@angular/core';
import { takeUntilDestroyed } from '@angular/core/rxjs-interop';
import { HttpClient, HttpErrorResponse } from '@angular/common/http';
import { DashboardHeader } from '@app/components/dashboard-header/dashboard-header';
import { PageShell } from '@app/components/page-shell/page-shell';
import { ApiEndpoint } from '@app/constants/const/api.const';
import { BACKEND_UNREACHABLE_MESSAGE, DISTANCE_FORMAT } from '@app/constants/const/mission.const';
import {
  DEGREES_PER_RADIAN,
  POSITION_FORMAT,
  ROBOT_STATUS_LABEL,
} from '@app/constants/const/robot.const';
import { MissionCommandResult } from '@app/constants/interfaces/mission-command-result.interface';
import { RobotStat } from '@app/constants/interfaces/robot-stat.interface';
import { MissionActionStatus } from '@app/constants/types/mission-action-status.type';
import { RobotStatus } from '@app/constants/types/robot-status.type';
import { MissionControlService } from '@app/services/mission-control.service';
import { RobotDataService } from '@app/services/robot-data.service';
import { formatHttpError } from '@app/utils/http-error';

@Component({
  selector: 'app-robot-stats-page',
  imports: [DecimalPipe, DashboardHeader, PageShell],
  templateUrl: './robot-stats-page.html',
  styleUrl: './robot-stats-page.scss',
})
export class RobotStatsPage {
  private static readonly homeToleranceMeters = 1;
  private static readonly minBatteryThreshold = 0;
  private static readonly maxBatteryThreshold = 100;
  private static readonly defaultBatteryThreshold = 30;
  private readonly robotData = inject(RobotDataService);
  private readonly missionControl = inject(MissionControlService);
  private readonly destroyRef = inject(DestroyRef);

  // Covers the start request; afterwards the robots' states say whether a mission is on.
  private readonly startRequested = signal(false);
  protected readonly missionRunning = computed(
    () => this.startRequested() || this.robotData.missionInProgress(),
  );
  protected readonly actionStatus = signal<MissionActionStatus>(MissionActionStatus.Idle);
  protected readonly actionError = signal('');
  private readonly missionRobotIds = signal<string[]>([]);
  protected readonly returnHomeRequested = signal(false);
  private readonly identifyErrors = signal<Record<string, string>>({});
  protected readonly batteryThreshold = signal(RobotStatsPage.defaultBatteryThreshold);
  protected readonly thresholdInput = signal(String(RobotStatsPage.defaultBatteryThreshold));
  protected readonly thresholdSaving = signal(false);
  protected readonly thresholdError = signal('');
  protected readonly thresholdSaved = signal('');

  protected readonly missionActionStatus = MissionActionStatus;
  protected readonly robotStatus = RobotStatus;
  protected readonly statusLabel = ROBOT_STATUS_LABEL;
  protected readonly positionFormat = POSITION_FORMAT;
  protected readonly distanceFormat = DISTANCE_FORMAT;
  protected readonly robots = this.robotData.all;

  protected readonly selectedCount = this.robotData.selectedCount;
  protected readonly selectedNames = this.robotData.selectedNames;

  constructor() {
    this.loadBatteryThreshold();
    effect(() => {
      const running = this.missionRunning();
      untracked(() => {
        if (
          !running &&
          (this.actionStatus() === MissionActionStatus.Moving ||
            this.actionStatus() === MissionActionStatus.Returning)
        ) {
          this.actionStatus.set(MissionActionStatus.Idle);
        }
      });
    });
  }

  protected count(status: RobotStatus): number {
    return this.robots().filter((robot) => robot.status === status).length;
  }

  protected isSelectable(robot: RobotStat): boolean {
    return this.robotData.isSelectable(robot);
  }

  protected isSelected(id: string): boolean {
    return this.robotData.isSelected(id);
  }

  protected headingDegrees(yaw: number): number {
    return Math.round(yaw * DEGREES_PER_RADIAN);
  }

  protected isIdentifying(robot: RobotStat): boolean {
    return robot.status === RobotStatus.Identifying;
  }

  protected canReturnHome(robot: RobotStat): boolean {
    return (
      robot.distanceToHome !== null &&
      robot.distanceToHome > RobotStatsPage.homeToleranceMeters &&
      (robot.status === RobotStatus.Mission ||
        robot.status === RobotStatus.Starting ||
        robot.status === RobotStatus.Online)
    );
  }

  protected canReturnMissionHome(): boolean {
    const missionRobotIds = new Set(this.targetRobotIds());
    return this.robots().some(
      (robot) => missionRobotIds.has(robot.id) && this.canReturnHome(robot),
    );
  }

  protected toggleSelect(robot: RobotStat): void {
    this.robotData.toggleSelect(robot);
  }

  protected startMission(): void {
    if (this.selectedCount() === 0 || this.missionRunning()) {
      return;
    }
    const robotIds = this.robotData.selectedIdList();
    this.missionRobotIds.set(robotIds);
    this.returnHomeRequested.set(false);
    this.robotData.clearSelection();
    this.startRequested.set(true);
    this.actionStatus.set(MissionActionStatus.Starting);
    this.missionControl
      .startMission(robotIds)
      .pipe(takeUntilDestroyed(this.destroyRef))
      .subscribe({
        next: () => {
          this.startRequested.set(false);
          this.actionStatus.set(MissionActionStatus.Moving);
        },
        error: (error: HttpErrorResponse) => {
          this.startRequested.set(false);
          // A stop during start makes the start fail on purpose.
          if (this.actionStatus() === MissionActionStatus.Starting) {
            this.actionError.set(this.refusalReason(error));
            this.actionStatus.set(MissionActionStatus.Error);
          }
        },
      });
  }

  protected stopMission(): void {
    this.actionStatus.set(MissionActionStatus.Stopping);
    const robotIds = this.targetRobotIds();
    this.missionControl
      .stopMission(robotIds)
      .pipe(takeUntilDestroyed(this.destroyRef))
      .subscribe({
        next: () => {
          this.actionStatus.set(MissionActionStatus.Stopped);
        },
        error: (error: HttpErrorResponse) => {
          this.actionError.set(this.refusalReason(error));
          this.actionStatus.set(MissionActionStatus.Error);
        },
      });
  }

  protected returnToHome(): void {
    if (this.returnHomeRequested() || !this.canReturnMissionHome()) {
      return;
    }
    this.returnHomeRequested.set(true);
    this.actionStatus.set(MissionActionStatus.Returning);
    const robotIds = this.targetRobotIds();
    const previousStatuses = this.markReturning(robotIds);
    this.missionControl
      .returnMissionHome(robotIds)
      .pipe(takeUntilDestroyed(this.destroyRef))
      .subscribe({
        next: () => this.actionStatus.set(MissionActionStatus.Returning),
        error: () => {
          this.returnHomeRequested.set(false);
          this.restoreStatuses(previousStatuses);
          this.actionError.set(BACKEND_UNREACHABLE_MESSAGE);
          this.actionStatus.set(MissionActionStatus.Error);
        },
      });
  }

  private targetRobotIds(): string[] {
    const recorded = this.missionRobotIds();
    if (recorded.length > 0) {
      return recorded;
    }
    return this.robots()
      .filter((robot) => robot.status === RobotStatus.Mission)
      .map((robot) => robot.id);
  }

  private refusalReason(error: HttpErrorResponse): string {
    const results: Record<string, MissionCommandResult> | undefined = error.error?.results;
    if (!results) {
      return error.error?.message ?? BACKEND_UNREACHABLE_MESSAGE;
    }
    return Object.entries(results)
      .map(([robotId, result]) => `${robotId} : ${result.message}`)
      .join(' ; ');
  }

  protected identifyError(id: string): string | undefined {
    return this.identifyErrors()[id];
  }

  protected identifyRobot(event: Event, robot: RobotStat): void {
    event.stopPropagation();
    if (this.isIdentifying(robot)) {
      return;
    }
    const previousStatus = robot.status;
    this.setIdentifyError(robot.id, undefined);
    this.robotData.setStatus(robot.id, RobotStatus.Identifying);
    this.missionControl
      .identifyRobot(robot.id)
      .pipe(takeUntilDestroyed(this.destroyRef))
      .subscribe({
        error: (error: HttpErrorResponse) => {
          this.robotData.setStatus(robot.id, previousStatus);
          this.setIdentifyError(robot.id, formatHttpError(error));
        },
      });
  }

  private setIdentifyError(id: string, message: string | undefined): void {
    this.identifyErrors.update((current) => {
      const next = { ...current };
      if (message === undefined) {
        delete next[id];
      } else {
        next[id] = message;
      }
      return next;
    });
  }

  protected returnRobotToHome(event: Event, robot: RobotStat): void {
    event.stopPropagation();
    if (!this.canReturnHome(robot)) {
      return;
    }
    this.actionStatus.set(MissionActionStatus.Returning);
    const previousStatus = robot.status;
    this.robotData.setStatus(robot.id, RobotStatus.Returning);
    this.missionControl
      .returnRobotHome(robot.id)
      .pipe(takeUntilDestroyed(this.destroyRef))
      .subscribe({
        next: () => this.actionStatus.set(MissionActionStatus.Returning),
        error: (error: HttpErrorResponse) => {
          this.robotData.setStatus(robot.id, previousStatus);
          this.actionError.set(this.refusalReason(error));
          this.actionStatus.set(MissionActionStatus.Error);
        },
      });
  }

  private markReturning(robotIds: string[]): Map<string, RobotStatus> {
    const previousStatuses = new Map<string, RobotStatus>();
    for (const robotId of robotIds) {
      const robot = this.robotData.getById(robotId);
      if (robot) {
        previousStatuses.set(robotId, robot.status);
        this.robotData.setStatus(robotId, RobotStatus.Returning);
      }
    }
    return previousStatuses;
  }

  private restoreStatuses(previousStatuses: Map<string, RobotStatus>): void {
    for (const [robotId, status] of previousStatuses) {
      this.robotData.setStatus(robotId, status);
    }
  }

  protected onThresholdInput(event: Event): void {
    const input = event.target as HTMLInputElement | null;
    this.thresholdInput.set(input?.value ?? '');
    this.thresholdError.set('');
    this.thresholdSaved.set('');
  }

  protected saveBatteryThreshold(): void {
    const parsed = Number(this.thresholdInput().trim());
    if (
      this.thresholdInput().trim() === '' ||
      !Number.isFinite(parsed) ||
      parsed < RobotStatsPage.minBatteryThreshold ||
      parsed > RobotStatsPage.maxBatteryThreshold
    ) {
      this.thresholdError.set('Le seuil doit être un nombre entre 0 et 100 %.');
      this.thresholdSaved.set('');
      return;
    }
    this.thresholdSaving.set(true);
    this.thresholdError.set('');
    this.thresholdSaved.set('');
    this.missionControl
      .setBatteryThreshold(parsed)
      .pipe(takeUntilDestroyed(this.destroyRef))
      .subscribe({
        next: ({ threshold }) => {
          this.batteryThreshold.set(threshold);
          this.thresholdInput.set(String(threshold));
          this.thresholdSaving.set(false);
          this.thresholdSaved.set(`Seuil appliqué : ${threshold}%`);
        },
        error: (error: HttpErrorResponse) => {
          this.thresholdSaving.set(false);
          this.thresholdError.set(formatHttpError(error));
        },
      });
  }

  private loadBatteryThreshold(): void {
    this.missionControl
      .getBatteryThreshold()
      .pipe(takeUntilDestroyed(this.destroyRef))
      .subscribe({
        next: ({ threshold }) => {
          if (Number.isFinite(threshold)) {
            this.batteryThreshold.set(threshold);
            this.thresholdInput.set(String(threshold));
          }
        },
        error: () => {
          // Keep the default 30% display if the backend is unreachable at startup.
        },
      });
  }
}
