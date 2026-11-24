import { HttpClient, HttpErrorResponse } from '@angular/common/http';
import { Injectable, computed, inject, signal } from '@angular/core';
import { Observable, catchError, forkJoin, map, of, tap } from 'rxjs';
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
import { RobotDataService } from '@app/services/robot-data.service';
import { environment } from '@environments/environment';

const SHOWN_ON_MAP = [TrajectoryStatus.Running, TrajectoryStatus.Blocked];

@Injectable({ providedIn: 'root' })
export class TrajectoryService {
  private readonly http = inject(HttpClient);
  private readonly robotData = inject(RobotDataService);
  private readonly latest = signal<ReadonlyMap<string, TrajectoryUpdate>>(new Map());
  private readonly blockedAlerts = signal<TrajectoryUpdate[]>([]);
  private readonly isPlanning = signal(false);
  private readonly robotId = signal<string | null>(null);
  // One draft per robot, kept while another robot is being planned.
  private readonly waypoints = signal<ReadonlyMap<string, Waypoint[]>>(new Map());
  private readonly busy = signal(false);
  private readonly outcome = signal<TrajectoryResult[]>([]);

  readonly planning = this.isPlanning.asReadonly();
  readonly plannedRobotId = this.robotId.asReadonly();
  readonly drafts = this.waypoints.asReadonly();
  readonly draft = computed(() => this.draftOf(this.robotId()));
  readonly sending = this.busy.asReadonly();
  readonly results = this.outcome.asReadonly();
  readonly alerts = this.blockedAlerts.asReadonly();
  readonly maxWaypoints = MAX_WAYPOINTS;
  // Robots launched together share the same moment; no robot gets a new trajectory until all are done.
  readonly missionInProgress = this.robotData.missionInProgress;

  readonly shownOnMap = computed(() =>
    [...this.latest().values()].filter((trajectory) => SHOWN_ON_MAP.includes(trajectory.status)),
  );

  readonly sendable = computed(() =>
    [...this.waypoints()]
      .filter(
        ([robotId, points]) =>
          points.length > 0 && this.canReceive(this.robotData.getById(robotId)),
      )
      .map(([robotId]) => robotId),
  );

  draftOf(robotId: string | null): Waypoint[] {
    return robotId === null ? [] : (this.waypoints().get(robotId) ?? []);
  }

  trajectoryOf(robotId: string): TrajectoryUpdate | undefined {
    return this.latest().get(robotId);
  }

  canReceive(robot: RobotStat | undefined): boolean {
    return (
      robot?.status === RobotStatus.Online &&
      !this.missionInProgress() &&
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
    this.outcome.set([]);
  }

  quitPlanning(): void {
    for (const trajectory of this.latest().values()) {
      if (trajectory.status === TrajectoryStatus.Running) {
        this.cancel(trajectory.id);
      }
    }
    this.waypoints.set(new Map());
    this.setPlanning(false);
  }

  selectRobot(robotId: string): void {
    this.robotId.set(robotId);
    this.outcome.set([]);
  }

  addWaypoint(point: Waypoint): void {
    const robotId = this.robotId();
    if (robotId === null || this.draftOf(robotId).length >= MAX_WAYPOINTS) {
      return;
    }
    this.setDraft(robotId, [...this.draftOf(robotId), point]);
    this.outcome.set([]);
  }

  removeWaypoint(index: number): void {
    this.editDraft((current) => current.filter((_, position) => position !== index));
  }

  removeLastWaypoint(): void {
    this.editDraft((current) => current.slice(0, -1));
  }

  clearDraft(): void {
    this.editDraft(() => []);
    this.outcome.set([]);
  }

  replan(robotId: string): void {
    this.isPlanning.set(true);
    this.robotId.set(robotId);
    this.setDraft(robotId, []);
    this.outcome.set([]);
    this.request(
      this.http.delete(this.url(robotId)),
      `${robotId} est prêt pour une nouvelle trajectoire`,
    );
  }

  private editDraft(change: (current: Waypoint[]) => Waypoint[]): void {
    const robotId = this.robotId();
    if (robotId !== null) {
      this.setDraft(robotId, change(this.draftOf(robotId)));
    }
  }

  private setDraft(robotId: string, points: Waypoint[]): void {
    this.waypoints.update((current) => {
      const next = new Map(current);
      if (points.length > 0) {
        next.set(robotId, points);
      } else {
        next.delete(robotId);
      }
      return next;
    });
  }

  private dismiss(robotId: string): void {
    this.blockedAlerts.update((alerts) => alerts.filter((alert) => alert.id !== robotId));
  }

  send(): void {
    const robotId = this.robotId();
    if (robotId !== null) {
      this.sendTo([robotId]);
    }
  }

  sendAll(): void {
    this.sendTo(this.sendable());
  }

  private sendTo(robotIds: string[]): void {
    const ready = robotIds.filter(
      (robotId) =>
        this.draftOf(robotId).length > 0 && this.canReceive(this.robotData.getById(robotId)),
    );
    if (ready.length === 0 || this.busy()) {
      return;
    }
    const requests = ready.map((robotId) => this.follow(robotId, this.draftOf(robotId)));
    this.busy.set(true);
    forkJoin(requests).subscribe((results) => {
      this.busy.set(false);
      this.outcome.set(results);
    });
  }

  private follow(robotId: string, waypoints: Waypoint[]): Observable<TrajectoryResult> {
    return this.answer(
      this.http.post(this.url(robotId), { waypoints }),
      `Trajectoire de ${waypoints.length} point(s) envoyée à ${robotId}`,
      robotId,
    ).pipe(
      tap((result) => {
        if (result.ok) {
          this.dismiss(robotId);
          this.setDraft(robotId, []);
        }
      }),
    );
  }

  cancel(robotId: string): void {
    this.request(this.http.delete(this.url(robotId)), `Trajectoire de ${robotId} arrêtée`);
  }

  private url(robotId: string): string {
    return `${environment.apiUrl}${ApiEndpoint.Robots}/${encodeURIComponent(robotId)}/${TRAJECTORY_PATH}`;
  }

  private request(request: Observable<unknown>, success: string): void {
    this.answer(request, success).subscribe((result) => this.outcome.set([result]));
  }

  private answer(
    request: Observable<unknown>,
    success: string,
    robotId?: string,
  ): Observable<TrajectoryResult> {
    return request.pipe(
      map((): TrajectoryResult => ({ ok: true, message: success })),
      catchError((error: HttpErrorResponse) => {
        const reason = (error.error as { message?: string } | null)?.message;
        const prefix = robotId ? `${robotId} : ` : '';
        return of({
          ok: false,
          message: `${prefix}${reason ? `Refusé : ${reason}` : 'Le serveur ne répond pas'}`,
        });
      }),
    );
  }
}
