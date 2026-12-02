import { DecimalPipe } from '@angular/common';
import { Component, computed, effect, inject, signal, untracked } from '@angular/core';
import { HttpClient, HttpErrorResponse } from '@angular/common/http';
import { DashboardHeader } from '@app/components/dashboard-header/dashboard-header';
import { PageShell } from '@app/components/page-shell/page-shell';
import { ApiEndpoint } from '@app/constants/const/api.const';
import { BACKEND_UNREACHABLE_MESSAGE, DISTANCE_FORMAT } from '@app/constants/const/mission.const';
import {
  BASE_THRESHOLD,
  BATTERY_THRESHOLD_PRESETS,
  DEGREES_PER_RADIAN,
  LOW_BATTERY_THRESHOLD_WARNING,
  MAX_BATTERY,
  POSITION_FORMAT,
  ROBOT_STATUS_LABEL,
  SLOPE_LABEL,
} from '@app/constants/const/robot.const';
import { MissionCommandResult } from '@app/constants/interfaces/mission-command-result.interface';
import { RobotStat } from '@app/constants/interfaces/robot-stat.interface';
import { MissionActionStatus } from '@app/constants/types/mission-action-status.type';
import { RobotStatus } from '@app/constants/types/robot-status.type';
import { RobotDataService } from '@app/services/robot-data.service';
import { SimulationService } from '@app/services/simulation.service';
import { environment } from '@environments/environment';

@Component({
  selector: 'app-robot-stats-page',
  imports: [DecimalPipe, DashboardHeader, PageShell],
  templateUrl: './robot-stats-page.html',
  styleUrl: './robot-stats-page.scss',
})
export class RobotStatsPage {
  private static readonly homeToleranceMeters = 1;
  private readonly robotData = inject(RobotDataService);
  private readonly http = inject(HttpClient);
  private readonly simulation = inject(SimulationService);

  // Covers the start request; afterwards the robots' states say whether a mission is on.
  private readonly startRequested = signal(false);
  protected readonly missionRunning = computed(
    () => this.startRequested() || this.robotData.missionInProgress(),
  );
  protected readonly returningHome = computed(() =>
    this.robotData.all().some((robot) => robot.status === RobotStatus.Returning),
  );
  protected readonly actionStatus = signal<MissionActionStatus>(MissionActionStatus.Idle);
  protected readonly actionError = signal('');
  private readonly missionRobotIds = signal<string[]>([]);
  private readonly identifyErrors = signal<Record<string, string>>({});
  private readonly recoveringIds = signal<ReadonlySet<string>>(new Set());
  private readonly recoverErrors = signal<Record<string, string>>({});
  protected readonly confirmingReset = signal(false);
  protected readonly resetting = this.simulation.sending;
  protected readonly resetResult = this.simulation.lastResult;
  protected readonly baseThreshold = BASE_THRESHOLD;
  protected readonly thresholdPresets = BATTERY_THRESHOLD_PRESETS;
  protected readonly batteryThreshold = signal(BASE_THRESHOLD);
  protected readonly thresholdInput = signal(BASE_THRESHOLD);
  protected readonly thresholdSaving = signal(false);
  protected readonly thresholdStatus = signal<'idle' | 'saved' | 'error'>('idle');
  protected readonly thresholdError = signal('');
  protected readonly thresholdDirty = computed(
    () => this.thresholdInput() !== this.batteryThreshold(),
  );
  protected readonly thresholdWarning = computed(() => {
    const value = this.thresholdInput();
    if (value < LOW_BATTERY_THRESHOLD_WARNING) {
      return 'Seuil très bas : le robot risque de manquer de batterie avant d’atteindre la base.';
    }
    if (
      this.thresholdDirty() &&
      this.robots().some((robot) => robot.status !== RobotStatus.Offline && robot.battery <= value)
    ) {
      return 'Attention : au moins un robot actif est déjà sous ce seuil et rentrera immédiatement.';
    }
    return '';
  });

  protected readonly missionActionStatus = MissionActionStatus;
  protected readonly robotStatus = RobotStatus;
  protected readonly statusLabel = ROBOT_STATUS_LABEL;
  protected readonly slopeLabel = SLOPE_LABEL;
  protected readonly positionFormat = POSITION_FORMAT;
  protected readonly distanceFormat = DISTANCE_FORMAT;
  protected readonly robots = this.robotData.all;

  protected readonly selectedCount = this.robotData.selectedCount;
  protected readonly selectedNames = this.robotData.selectedNames;

  constructor() {
    // On opening, and after each reset: the new robots are back to the default threshold.
    effect(() => {
      this.simulation.resets();
      untracked(() => this.loadBatteryThreshold());
    });
    effect(() => {
      const running = this.missionRunning();
      const returning = this.returningHome();
      untracked(() => {
        const status = this.actionStatus();
        if (
          (!running && status === MissionActionStatus.Moving) ||
          (!running && !returning && status === MissionActionStatus.Returning)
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

  private canReturnHome(robot: RobotStat): boolean {
    return (
      robot.distanceToHome !== null &&
      robot.distanceToHome > RobotStatsPage.homeToleranceMeters &&
      (robot.status === RobotStatus.Mission ||
        robot.status === RobotStatus.Starting ||
        robot.status === RobotStatus.Online)
    );
  }

  protected canReturnFleetHome(): boolean {
    return this.robots().some((robot) => this.canReturnHome(robot));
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
    this.robotData.clearSelection();
    this.startRequested.set(true);
    this.actionStatus.set(MissionActionStatus.Starting);
    this.http
      .post(`${environment.apiUrl}${ApiEndpoint.MissionStart}`, { robots: robotIds })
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
    this.http
      .post(`${environment.apiUrl}${ApiEndpoint.MissionStop}`, { robots: robotIds })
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
    if (this.returningHome() || !this.canReturnFleetHome()) {
      return;
    }
    this.actionStatus.set(MissionActionStatus.Returning);
    const robotIds = this.robots()
      .filter((robot) => this.canReturnHome(robot))
      .map((robot) => robot.id);
    const previousStatuses = this.markReturning(robotIds);
    this.http.post(`${environment.apiUrl}${ApiEndpoint.MissionReturnHome}`, {}).subscribe({
      next: () => this.actionStatus.set(MissionActionStatus.Returning),
      error: () => {
        this.restoreStatuses(previousStatuses);
        this.actionError.set(BACKEND_UNREACHABLE_MESSAGE);
        this.actionStatus.set(MissionActionStatus.Error);
      },
    });
  }

  protected askReset(): void {
    this.simulation.clearResult();
    this.confirmingReset.set(true);
  }

  protected cancelReset(): void {
    this.confirmingReset.set(false);
  }

  protected confirmReset(): void {
    this.confirmingReset.set(false);
    this.simulation.reset();
  }

  protected dismissResetResult(): void {
    this.simulation.clearResult();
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

  protected isRecovering(id: string): boolean {
    return this.recoveringIds().has(id);
  }

  protected recoverError(id: string): string | undefined {
    return this.recoverErrors()[id];
  }

  protected recoverRobot(event: Event, robot: RobotStat): void {
    event.stopPropagation();
    if (this.isRecovering(robot.id)) {
      return;
    }
    this.setRecoverError(robot.id, undefined);
    this.setRecovering(robot.id, true);
    this.http
      .post(`${environment.apiUrl}${ApiEndpoint.MissionStop}`, { robots: [robot.id] })
      .subscribe({
        next: () => {
          this.setRecovering(robot.id, false);
        },
        error: (error: HttpErrorResponse) => {
          this.setRecovering(robot.id, false);
          this.setRecoverError(robot.id, this.refusalReason(error));
        },
      });
  }

  private setRecovering(id: string, recovering: boolean): void {
    this.recoveringIds.update((current) => {
      const next = new Set(current);
      if (recovering) {
        next.add(id);
      } else {
        next.delete(id);
      }
      return next;
    });
  }

  private setRecoverError(id: string, message: string | undefined): void {
    this.recoverErrors.update((current) => {
      const next = { ...current };
      if (message === undefined) {
        delete next[id];
      } else {
        next[id] = message;
      }
      return next;
    });
  }

  protected identifyRobot(event: Event, robot: RobotStat): void {
    event.stopPropagation();
    if (this.isIdentifying(robot)) {
      return;
    }
    const previousStatus = robot.status;
    this.setIdentifyError(robot.id, undefined);
    this.robotData.setStatus(robot.id, RobotStatus.Identifying);
    this.http.post(`${environment.apiUrl}/robots/${robot.id}/identify`, {}).subscribe({
      error: (error: HttpErrorResponse) => {
        this.robotData.setStatus(robot.id, previousStatus);
        this.setIdentifyError(robot.id, error.error?.message ?? BACKEND_UNREACHABLE_MESSAGE);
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

  protected onThresholdInput(rawValue: string | number): void {
    const parsed = Number(rawValue);
    if (Number.isNaN(parsed)) {
      return;
    }
    const clamped = Math.max(0, Math.min(MAX_BATTERY, Math.round(parsed)));
    this.thresholdInput.set(clamped);
    this.thresholdStatus.set('idle');
  }

  protected setThresholdPreset(value: number): void {
    this.thresholdInput.set(value);
    this.thresholdStatus.set('idle');
  }

  protected cancelThresholdEdit(): void {
    this.thresholdInput.set(this.batteryThreshold());
    this.thresholdStatus.set('idle');
    this.thresholdError.set('');
  }

  protected resetDefaultThreshold(): void {
    this.thresholdInput.set(BASE_THRESHOLD);
    this.thresholdStatus.set('idle');
  }

  protected saveBatteryThreshold(): void {
    if (this.thresholdSaving()) {
      return;
    }
    const threshold = Math.max(0, Math.min(MAX_BATTERY, Math.round(this.thresholdInput())));
    this.thresholdInput.set(threshold);
    this.thresholdSaving.set(true);
    this.thresholdStatus.set('idle');
    this.thresholdError.set('');

    this.http
      .put<{ threshold: number }>(`${environment.apiUrl}${ApiEndpoint.BatteryThreshold}`, {
        threshold,
      })
      .subscribe({
        next: (response) => {
          this.batteryThreshold.set(response.threshold ?? threshold);
          this.thresholdInput.set(response.threshold ?? threshold);
          this.thresholdSaving.set(false);
          this.thresholdStatus.set('saved');
        },
        error: (error: HttpErrorResponse) => {
          this.thresholdSaving.set(false);
          this.thresholdError.set(this.refusalReason(error));
          this.thresholdStatus.set('error');
        },
      });
  }

  private loadBatteryThreshold(): void {
    this.http
      .get<{ threshold: number }>(`${environment.apiUrl}${ApiEndpoint.BatteryThreshold}`)
      .subscribe({
        next: (response) => {
          if (typeof response?.threshold === 'number') {
            const value = Math.round(response.threshold);
            this.batteryThreshold.set(value);
            this.thresholdInput.set(value);
          }
        },
      });
  }
}
