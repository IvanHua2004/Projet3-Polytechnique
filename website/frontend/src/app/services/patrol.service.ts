import { HttpClient, HttpErrorResponse } from '@angular/common/http';
import { Injectable, computed, inject, signal } from '@angular/core';
import { Observable, catchError, map, of } from 'rxjs';
import { ApiEndpoint } from '@app/constants/const/api.const';
import { MAX_CHECKPOINTS, MIN_CHECKPOINTS } from '@app/constants/const/patrol.const';
import { MissionCommandResult } from '@app/constants/interfaces/mission-command-result.interface';
import {
  Patrol,
  PatrolCommandResponse,
  PatrolSnapshot,
} from '@app/constants/interfaces/patrol.interface';
import {
  TrajectoryResult,
  TrajectoryUpdate,
  Waypoint,
} from '@app/constants/interfaces/trajectory.interface';
import { MapDataService } from '@app/services/map-data.service';
import { RobotDataService } from '@app/services/robot-data.service';
import { TrajectoryService } from '@app/services/trajectory.service';
import { environment } from '@environments/environment';

const SERVER_DOWN_MESSAGE = 'Le serveur ne répond pas';
const UNEXPLORED_MESSAGE =
  'Ce point est dans une zone non explorée de la carte : choisissez-en un dans la zone explorée';
// The key of an answer that is about the request as a whole rather than one robot.
const WHOLE_REQUEST = '';

// Patrols (R.F.29): each robot loops over its own checkpoints until the operator stops them all.
@Injectable({ providedIn: 'root' })
export class PatrolService {
  private readonly http = inject(HttpClient);
  private readonly mapData = inject(MapDataService);
  private readonly robotData = inject(RobotDataService);
  private readonly trajectoryData = inject(TrajectoryService);
  private readonly isPlanning = signal(false);
  private readonly robotId = signal<string | null>(null);
  // One loop per robot, all launched together.
  private readonly checkpoints = signal<ReadonlyMap<string, Waypoint[]>>(new Map());
  private readonly busy = signal(false);
  private readonly outcome = signal<TrajectoryResult[]>([]);
  private readonly latest = signal<Patrol | null>(null);

  readonly planning = this.isPlanning.asReadonly();
  readonly plannedRobotId = this.robotId.asReadonly();
  readonly drafts = this.checkpoints.asReadonly();
  readonly draft = computed(() => this.draftOf(this.robotId()));
  readonly sending = this.busy.asReadonly();
  readonly results = this.outcome.asReadonly();
  readonly patrol = this.latest.asReadonly();
  readonly running = computed(() => this.latest()?.running ?? false);
  readonly snapshots = computed(() => this.latest()?.snapshots ?? []);
  readonly minCheckpoints = MIN_CHECKPOINTS;
  readonly maxCheckpoints = MAX_CHECKPOINTS;

  // The robots whose loop is complete, entirely in explored space, and that can set off now.
  readonly launchable = computed(() =>
    [...this.checkpoints()]
      .filter(
        ([robotId, points]) =>
          points.length >= MIN_CHECKPOINTS &&
          this.unexploredOf(robotId).length === 0 &&
          this.canReceive(robotId),
      )
      .map(([robotId]) => robotId),
  );

  constructor() {
    this.reload();
  }

  reload(): void {
    this.http.get<{ patrol: Patrol | null }>(this.url(ApiEndpoint.Patrol)).subscribe({
      next: ({ patrol }) => this.latest.set(patrol),
      error: () => undefined,
    });
  }

  addSnapshot(snapshot: PatrolSnapshot): void {
    const current = this.latest();
    if (current?.id !== snapshot.missionId) {
      // A patrol this dashboard has not loaded yet: fetch it whole.
      this.reload();
      return;
    }
    if (!current.snapshots.some((known) => known.id === snapshot.id)) {
      this.latest.set({ ...current, snapshots: [...current.snapshots, snapshot] });
    }
  }

  // Where the robot is in its loop, while it patrols.
  progressOf(robotId: string): TrajectoryUpdate | undefined {
    const trajectory = this.trajectoryData.trajectoryOf(robotId);
    return trajectory?.patrol && this.running() ? trajectory : undefined;
  }

  canReceive(robotId: string | null): boolean {
    return robotId !== null && this.trajectoryData.canReceive(this.robotData.getById(robotId));
  }

  draftOf(robotId: string | null): Waypoint[] {
    return robotId === null ? [] : (this.checkpoints().get(robotId) ?? []);
  }

  // The positions, in its draft, of the robot's checkpoints no robot has mapped yet: Nav2 cannot plan to them.
  // Loaded ones can be there, and become valid as exploration reaches them.
  unexploredOf(robotId: string | null): number[] {
    return this.draftOf(robotId).flatMap((point, index) =>
      this.mapData.isExplored(point, true) ? [] : [index],
    );
  }

  setPlanning(planning: boolean): void {
    this.isPlanning.set(planning);
    this.outcome.set([]);
  }

  forgetDrafts(): void {
    this.setPlanning(false);
    this.checkpoints.set(new Map());
  }

  selectRobot(robotId: string): void {
    this.robotId.set(robotId);
    this.outcome.set([]);
  }

  addCheckpoint(point: Waypoint): void {
    const robotId = this.robotId();
    if (robotId === null || this.draftOf(robotId).length >= MAX_CHECKPOINTS) {
      return;
    }
    if (!this.mapData.isExplored(point, true)) {
      this.outcome.set([{ ok: false, message: UNEXPLORED_MESSAGE }]);
      return;
    }
    this.setDraft(robotId, [...this.draftOf(robotId), point]);
    this.outcome.set([]);
  }

  refuse(message: string): void {
    this.outcome.set([{ ok: false, message }]);
  }

  removeCheckpoint(index: number): void {
    this.editDraft((current) => current.filter((_, position) => position !== index));
  }

  removeLastCheckpoint(): void {
    this.editDraft((current) => current.slice(0, -1));
  }

  clearDraft(): void {
    this.editDraft(() => []);
    this.outcome.set([]);
  }

  // The checkpoints of the backend's configuration file replace the drafts of the robots it names.
  loadConfiguration(): void {
    this.busy.set(true);
    this.http
      .get<{ robots: Record<string, Waypoint[]> }>(this.url(ApiEndpoint.PatrolCheckpoints))
      .subscribe({
        next: ({ robots }) => {
          this.busy.set(false);
          const known = Object.entries(robots).filter(([robotId]) =>
            this.robotData.getById(robotId),
          );
          known.forEach(([robotId, points]) =>
            this.setDraft(robotId, points.slice(0, MAX_CHECKPOINTS)),
          );
          if (this.robotId() === null && known.length > 0) {
            this.robotId.set(known[0][0]);
          }
          this.outcome.set([
            known.length > 0
              ? {
                  ok: true,
                  message: `Points de contrôle chargés pour ${known.map(([robotId]) => robotId).join(', ')}`,
                }
              : { ok: false, message: 'La configuration ne nomme aucun robot connu' },
          ]);
        },
        error: (error: HttpErrorResponse) => {
          this.busy.set(false);
          this.outcome.set([{ ok: false, message: this.reason(error) }]);
        },
      });
  }

  start(): void {
    const robotIds = this.launchable();
    if (robotIds.length === 0 || this.busy()) {
      return;
    }
    const robots = Object.fromEntries(robotIds.map((robotId) => [robotId, this.draftOf(robotId)]));
    this.busy.set(true);
    this.send(this.url(ApiEndpoint.PatrolStart), { robots }).subscribe((results) => {
      this.busy.set(false);
      Object.entries(results).forEach(([robotId, result]) => {
        if (result.accepted) {
          this.setDraft(robotId, []);
        }
      });
      this.outcome.set(
        this.describe(
          results,
          (robotId) => `patrouille de ${robots[robotId].length} points lancée`,
        ),
      );
      this.reload();
    });
  }

  stop(): void {
    if (this.busy()) {
      return;
    }
    this.busy.set(true);
    this.send(this.url(ApiEndpoint.PatrolStop), {}).subscribe((results) => {
      this.busy.set(false);
      this.outcome.set(this.describe(results, () => 'patrouille arrêtée'));
    });
  }

  private send(url: string, body: object): Observable<Record<string, MissionCommandResult>> {
    return this.http.post<PatrolCommandResponse>(url, body).pipe(
      map((response) => response.results ?? {}),
      // A refusal (409) still says what each robot answered; anything else is one reason for all.
      catchError((error: HttpErrorResponse) => {
        const results = (error.error as PatrolCommandResponse | null)?.results;
        return of(results ?? { [WHOLE_REQUEST]: { accepted: false, message: this.reason(error) } });
      }),
    );
  }

  private describe(
    results: Record<string, MissionCommandResult>,
    success: (robotId: string) => string,
  ): TrajectoryResult[] {
    return Object.entries(results).map(([robotId, result]) => {
      const prefix = robotId === WHOLE_REQUEST ? '' : `${robotId} : `;
      return result.accepted
        ? { ok: true, message: `${prefix}${success(robotId)}` }
        : {
            ok: false,
            message:
              robotId === WHOLE_REQUEST ? result.message : `${prefix}Refusé : ${result.message}`,
          };
    });
  }

  private reason(error: HttpErrorResponse): string {
    const message = (error.error as PatrolCommandResponse | null)?.message;
    return message ? `Refusé : ${message}` : SERVER_DOWN_MESSAGE;
  }

  private editDraft(change: (current: Waypoint[]) => Waypoint[]): void {
    const robotId = this.robotId();
    if (robotId !== null) {
      this.setDraft(robotId, change(this.draftOf(robotId)));
    }
  }

  private setDraft(robotId: string, points: Waypoint[]): void {
    this.checkpoints.update((current) => {
      const next = new Map(current);
      if (points.length > 0) {
        next.set(robotId, points);
      } else {
        next.delete(robotId);
      }
      return next;
    });
  }

  private url(endpoint: ApiEndpoint): string {
    return `${environment.apiUrl}${endpoint}`;
  }
}
