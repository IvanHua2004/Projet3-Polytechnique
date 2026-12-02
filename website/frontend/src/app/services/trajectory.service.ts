import { HttpClient, HttpErrorResponse } from '@angular/common/http';
import { Injectable, computed, inject, signal } from '@angular/core';
import { Observable, Subscription, catchError, map, of, tap } from 'rxjs';
import { RobotStat } from '@app/constants/interfaces/robot-stat.interface';
import { RobotStatus } from '@app/constants/types/robot-status.type';
import { MISSION_STATUSES } from '@app/constants/const/robot.const';
import { ApiEndpoint } from '@app/constants/const/api.const';
import {
  MAX_WAYPOINTS,
  PATHS_PATH,
  TRAJECTORY_PATH,
  UNEXPLORED_WAYPOINT_MESSAGE,
} from '@app/constants/const/trajectory.const';
import {
  CandidatePathsResponse,
  TrajectoryMode,
  TrajectoryResult,
  TrajectoryStatus,
  TrajectoryUpdate,
  Waypoint,
} from '@app/constants/interfaces/trajectory.interface';
import { MapDataService } from '@app/services/map-data.service';
import { RobotDataService } from '@app/services/robot-data.service';
import {
  INITIAL_PLAN,
  PlanEvent,
  PlanPhase,
  PlanState,
  chosenPathOf,
  isBusy,
  routeOf,
  transition,
} from '@app/utils/trajectory-machine';
import { environment } from '@environments/environment';

const SHOWN_ON_MAP = [TrajectoryStatus.Running, TrajectoryStatus.Blocked];

@Injectable({ providedIn: 'root' })
export class TrajectoryService {
  private readonly http = inject(HttpClient);
  private readonly robotData = inject(RobotDataService);
  private readonly mapData = inject(MapDataService);
  private readonly latest = signal<ReadonlyMap<string, TrajectoryUpdate>>(new Map());
  private readonly blockedAlerts = signal<TrajectoryUpdate[]>([]);
  private readonly isPlanning = signal(false);
  private readonly robotId = signal<string | null>(null);
  private readonly states = signal<ReadonlyMap<string, PlanState>>(new Map());
  private readonly outcome = signal<TrajectoryResult[]>([]);
  private readonly pathsRequests = new Map<string, Subscription>();

  readonly planning = this.isPlanning.asReadonly();
  readonly plannedRobotId = this.robotId.asReadonly();
  readonly results = this.outcome.asReadonly();
  readonly alerts = this.blockedAlerts.asReadonly();
  readonly maxWaypoints = MAX_WAYPOINTS;
  readonly plan = computed(() => this.stateOf(this.robotId()));
  readonly mode = computed(() => this.plan().mode);
  readonly draft = computed(() => this.plan().waypoints);
  readonly destination = computed(() => this.plan().destination);
  readonly candidates = computed(() => this.plan().paths);
  readonly chosenPathId = computed(() => this.plan().chosenId);
  readonly chosenPath = computed(() => chosenPathOf(this.plan()));
  readonly computing = computed(() => this.plan().phase === PlanPhase.Computing);
  readonly sending = computed(() => this.plan().phase === PlanPhase.Sending);

  readonly drafts = computed(
    () =>
      new Map(
        [...this.states()].flatMap(([robotId, state]) =>
          state.mode === TrajectoryMode.Waypoints && state.waypoints.length > 0
            ? [[robotId, state.waypoints] as const]
            : [],
        ),
      ),
  );

  readonly shownOnMap = computed(() =>
    [...this.latest().values()].filter((trajectory) => SHOWN_ON_MAP.includes(trajectory.status)),
  );

  trajectoryOf(robotId: string): TrajectoryUpdate | undefined {
    return this.latest().get(robotId);
  }

  canReceive(robot: RobotStat | undefined): boolean {
    return (
      robot?.status === RobotStatus.Online &&
      !isBusy(this.stateOf(robot.id)) &&
      this.trajectoryOf(robot.id)?.status !== TrajectoryStatus.Running
    );
  }

  inMission(robot: RobotStat | undefined): boolean {
    return robot !== undefined && MISSION_STATUSES.includes(robot.status);
  }

  update(trajectory: TrajectoryUpdate): void {
    this.latest.update((current) => new Map(current).set(trajectory.id, trajectory));
    // A patrol is a mission: its robots stay « En mission ».
    this.robotData.setTraveling(
      trajectory.id,
      trajectory.status === TrajectoryStatus.Running && !trajectory.patrol,
    );
    this.blockedAlerts.update((alerts) => {
      const others = alerts.filter((alert) => alert.id !== trajectory.id);
      return trajectory.status === TrajectoryStatus.Blocked ? [...others, trajectory] : others;
    });
    this.dispatch(trajectory.id, {
      type: 'progress',
      status: trajectory.status,
      mode: trajectory.mode,
    });
  }

  setPlanning(planning: boolean): void {
    this.isPlanning.set(planning);
    this.outcome.set([]);
    if (!planning) {
      [...this.states()]
        .filter(([, state]) => state.mode === TrajectoryMode.Destination)
        .forEach(([robotId]) => this.clearCandidates(robotId));
    }
  }

  forgetAll(): void {
    [...this.pathsRequests.keys()].forEach((robotId) => this.cancelPathsRequest(robotId));
    this.setPlanning(false);
    [...this.latest().keys()].forEach((robotId) => this.robotData.setTraveling(robotId, false));
    this.latest.set(new Map());
    this.blockedAlerts.set([]);
    this.states.set(new Map());
  }

  selectRobot(robotId: string): void {
    this.robotId.set(robotId);
    this.outcome.set([]);
  }

  setMode(mode: TrajectoryMode): void {
    const robotId = this.robotId();
    if (robotId === null) {
      return;
    }
    if (this.stateOf(robotId).phase === PlanPhase.Computing) {
      this.clearCandidates(robotId);
    }
    this.dispatch(robotId, { type: 'setMode', mode });
    this.outcome.set([]);
  }

  chooseDestination(point: Waypoint): void {
    const robotId = this.robotId();
    if (robotId === null) {
      return;
    }
    this.cancelPathsRequest(robotId);
    if (!this.dispatch(robotId, { type: 'pickDestination', point })) {
      return;
    }
    this.outcome.set([]);
    const request = this.http
      .get<CandidatePathsResponse>(this.robotUrl(robotId, PATHS_PATH), {
        params: { x: point.x, y: point.y },
      })
      .subscribe({
        next: (response) => {
          this.pathsRequests.delete(robotId);
          this.dispatch(robotId, {
            type: 'pathsFound',
            destination: response.destination,
            paths: response.paths,
          });
        },
        error: (error: HttpErrorResponse) => {
          this.pathsRequests.delete(robotId);
          this.dispatch(robotId, { type: 'pathsFailed' });
          this.outcome.set([this.refusal(error, robotId)]);
        },
      });
    if (!request.closed) {
      this.pathsRequests.set(robotId, request);
    }
  }

  choosePath(pathId: string, robotId: string | null = this.robotId()): void {
    if (robotId !== null) {
      this.dispatch(robotId, { type: 'choosePath', pathId });
    }
  }

  clearCandidates(robotId: string | null = this.robotId()): void {
    if (robotId === null || this.modeOf(robotId) !== TrajectoryMode.Destination) {
      return;
    }
    this.cancelPathsRequest(robotId);
    this.dispatch(robotId, { type: 'clear' });
  }

  addWaypoint(point: Waypoint): void {
    const robotId = this.robotId();
    if (robotId === null || this.modeOf(robotId) !== TrajectoryMode.Waypoints) {
      return;
    }
    if (!this.mapData.isExplored(point)) {
      this.outcome.set([{ ok: false, message: UNEXPLORED_WAYPOINT_MESSAGE }]);
      return;
    }
    this.dispatch(robotId, { type: 'addWaypoint', point });
    this.outcome.set([]);
  }

  refuse(message: string): void {
    this.outcome.set([{ ok: false, message }]);
  }

  removeWaypoint(index: number): void {
    this.dispatchCurrent({ type: 'removeWaypoint', index });
  }

  removeLastWaypoint(): void {
    this.dispatchCurrent({ type: 'removeLastWaypoint' });
  }

  clearDraft(): void {
    this.dispatchCurrent({ type: 'clear' });
    this.outcome.set([]);
  }

  replan(robotId: string): void {
    this.isPlanning.set(true);
    this.robotId.set(robotId);
    this.cancelPathsRequest(robotId);
    this.dispatch(robotId, {
      type: 'replan',
      mode: this.trajectoryOf(robotId)?.mode ?? TrajectoryMode.Waypoints,
    });
    this.outcome.set([]);
    this.request(
      this.http.delete(this.url(robotId)),
      `${robotId} est prêt pour une nouvelle trajectoire`,
    );
  }

  send(): void {
    const robotId = this.robotId();
    if (robotId === null) {
      return;
    }
    const state = this.stateOf(robotId);
    const waypoints = routeOf(state);
    if (!waypoints || !this.canReceive(this.robotData.getById(robotId))) {
      return;
    }
    this.dispatch(robotId, { type: 'send' });
    this.follow(robotId, waypoints, state.mode).subscribe((result) => {
      this.dispatch(robotId, { type: result.ok ? 'sendAccepted' : 'sendRefused' });
      this.outcome.set([result]);
    });
  }

  private stateOf(robotId: string | null): PlanState {
    return (robotId === null ? undefined : this.states().get(robotId)) ?? INITIAL_PLAN;
  }

  private modeOf(robotId: string): TrajectoryMode {
    return this.stateOf(robotId).mode;
  }

  private dispatch(robotId: string, event: PlanEvent): boolean {
    const current = this.stateOf(robotId);
    const next = transition(current, event);
    if (next === current) {
      return false;
    }
    this.states.update((states) => new Map(states).set(robotId, next));
    return true;
  }

  private dispatchCurrent(event: PlanEvent): void {
    const robotId = this.robotId();
    if (robotId !== null) {
      this.dispatch(robotId, event);
    }
  }

  private cancelPathsRequest(robotId: string): void {
    this.pathsRequests.get(robotId)?.unsubscribe();
    this.pathsRequests.delete(robotId);
  }

  private dismiss(robotId: string): void {
    this.blockedAlerts.update((alerts) => alerts.filter((alert) => alert.id !== robotId));
  }

  private follow(
    robotId: string,
    waypoints: Waypoint[],
    mode: TrajectoryMode,
  ): Observable<TrajectoryResult> {
    return this.answer(
      this.http.post(this.url(robotId), { waypoints, mode }),
      mode === TrajectoryMode.Destination
        ? `Trajet vers la destination envoyé à ${robotId}`
        : `Trajectoire de ${waypoints.length} point(s) envoyée à ${robotId}`,
      robotId,
    ).pipe(
      tap((result) => {
        if (result.ok) {
          this.dismiss(robotId);
        }
      }),
    );
  }

  cancel(robotId: string): void {
    this.request(this.http.delete(this.url(robotId)), `Trajectoire de ${robotId} arrêtée`);
  }

  private url(robotId: string): string {
    return this.robotUrl(robotId, TRAJECTORY_PATH);
  }

  private robotUrl(robotId: string, path: string): string {
    return `${environment.apiUrl}${ApiEndpoint.Robots}/${encodeURIComponent(robotId)}/${path}`;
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
      catchError((error: HttpErrorResponse) => of(this.refusal(error, robotId))),
    );
  }

  private refusal(error: HttpErrorResponse, robotId?: string): TrajectoryResult {
    const reason = (error.error as { message?: string } | null)?.message;
    const prefix = robotId ? `${robotId} : ` : '';
    return {
      ok: false,
      message: `${prefix}${reason ? `Refusé : ${reason}` : 'Le serveur ne répond pas'}`,
    };
  }
}
