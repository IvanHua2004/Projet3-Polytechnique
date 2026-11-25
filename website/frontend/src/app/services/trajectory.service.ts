import { HttpClient, HttpErrorResponse } from '@angular/common/http';
import { Injectable, computed, inject, signal } from '@angular/core';
import { Observable, catchError, map, of } from 'rxjs';
import { RobotStat } from '@app/constants/interfaces/robot-stat.interface';
import { RobotStatus } from '@app/constants/types/robot-status.type';
import { ApiEndpoint } from '@app/constants/const/api.const';
import { MAX_WAYPOINTS, TRAJECTORY_PATH } from '@app/constants/const/trajectory.const';
import {
  TrajectoryResult,
  TrajectoryStatus,
  TrajectoryUpdate,
  Waypoint,
} from '@app/constants/interfaces/trajectory.interface';
import { environment } from '@environments/environment';

const SHOWN_ON_MAP = [TrajectoryStatus.Running, TrajectoryStatus.Blocked];

@Injectable({ providedIn: 'root' })
export class TrajectoryService {
  private readonly http = inject(HttpClient);
  private readonly latest = signal<ReadonlyMap<string, TrajectoryUpdate>>(new Map());
  private readonly blockedAlerts = signal<TrajectoryUpdate[]>([]);
  private readonly isPlanning = signal(false);
  private readonly robotId = signal<string | null>(null);
  private readonly waypoints = signal<Waypoint[]>([]);
  private readonly busy = signal(false);
  private readonly outcome = signal<TrajectoryResult | null>(null);

  readonly planning = this.isPlanning.asReadonly();
  readonly plannedRobotId = this.robotId.asReadonly();
  readonly draft = this.waypoints.asReadonly();
  readonly sending = this.busy.asReadonly();
  readonly lastResult = this.outcome.asReadonly();
  readonly alerts = this.blockedAlerts.asReadonly();
  readonly maxWaypoints = MAX_WAYPOINTS;

  readonly shownOnMap = computed(() =>
    [...this.latest().values()].filter((trajectory) => SHOWN_ON_MAP.includes(trajectory.status)),
  );

  trajectoryOf(robotId: string): TrajectoryUpdate | undefined {
    return this.latest().get(robotId);
  }

  canReceive(robot: RobotStat | undefined): boolean {
    return (
      robot?.status === RobotStatus.Online &&
      this.trajectoryOf(robot.id)?.status !== TrajectoryStatus.Running
    );
  }

  update(trajectory: TrajectoryUpdate): void {
    this.latest.update((current) => new Map(current).set(trajectory.id, trajectory));
    this.blockedAlerts.update((alerts) => {
      const others = alerts.filter((alert) => alert.id !== trajectory.id);
      return trajectory.status === TrajectoryStatus.Blocked ? [...others, trajectory] : others;
    });
  }

  setPlanning(planning: boolean): void {
    this.isPlanning.set(planning);
    this.outcome.set(null);
  }

  quitPlanning(): void {
    for (const trajectory of this.latest().values()) {
      if (trajectory.status === TrajectoryStatus.Running) {
        this.cancel(trajectory.id);
      }
    }
    this.waypoints.set([]);
    this.setPlanning(false);
  }

  selectRobot(robotId: string): void {
    if (this.robotId() !== robotId) {
      this.robotId.set(robotId);
      this.waypoints.set([]);
    }
    this.outcome.set(null);
  }

  addWaypoint(point: Waypoint): void {
    if (this.robotId() === null || this.waypoints().length >= MAX_WAYPOINTS) {
      return;
    }
    this.waypoints.update((current) => [...current, point]);
    this.outcome.set(null);
  }

  removeWaypoint(index: number): void {
    this.waypoints.update((current) => current.filter((_, position) => position !== index));
  }

  removeLastWaypoint(): void {
    this.waypoints.update((current) => current.slice(0, -1));
  }

  clearDraft(): void {
    this.waypoints.set([]);
    this.outcome.set(null);
  }

  replan(robotId: string): void {
    this.isPlanning.set(true);
    this.robotId.set(robotId);
    this.waypoints.set([]);
    this.outcome.set(null);
    this.request(
      this.http.delete(this.url(robotId)),
      `${robotId} est prêt pour une nouvelle trajectoire`,
    );
  }

  private dismiss(robotId: string): void {
    this.blockedAlerts.update((alerts) => alerts.filter((alert) => alert.id !== robotId));
  }

  send(): void {
    const robotId = this.robotId();
    const waypoints = this.waypoints();
    if (robotId === null || waypoints.length === 0 || this.busy()) {
      return;
    }
    this.busy.set(true);
    this.request(
      this.http.post(this.url(robotId), { waypoints }),
      `Trajectoire de ${waypoints.length} point(s) envoyée à ${robotId}`,
      () => {
        this.dismiss(robotId);
        this.waypoints.set([]);
      },
    );
  }

  cancel(robotId: string): void {
    this.request(this.http.delete(this.url(robotId)), `Trajectoire de ${robotId} arrêtée`);
  }

  private url(robotId: string): string {
    return `${environment.apiUrl}${ApiEndpoint.Robots}/${encodeURIComponent(robotId)}/${TRAJECTORY_PATH}`;
  }

  private request(request: Observable<unknown>, success: string, onSuccess?: () => void): void {
    request
      .pipe(
        map((): TrajectoryResult => ({ ok: true, message: success })),
        catchError((error: HttpErrorResponse) => {
          const reason = (error.error as { message?: string } | null)?.message;
          return of({
            ok: false,
            message: reason ? `Refusé : ${reason}` : 'Le serveur ne répond pas',
          });
        }),
      )
      .subscribe((result) => {
        this.busy.set(false);
        this.outcome.set(result);
        if (result.ok) {
          onSuccess?.();
        }
      });
  }
}
