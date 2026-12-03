import { DatePipe, DecimalPipe, KeyValuePipe, UpperCasePipe } from '@angular/common';
import {
  Component,
  ElementRef,
  Injector,
  Resource,
  afterNextRender,
  computed,
  effect,
  inject,
  input,
  signal,
  untracked,
  viewChild,
} from '@angular/core';
import { rxResource, takeUntilDestroyed } from '@angular/core/rxjs-interop';
import { PatrolGallery } from '@app/components/patrol-gallery/patrol-gallery';
import { SemanticMarker } from '@app/components/semantic-marker/semantic-marker';
import { FULL_PERCENT } from '@app/constants/const/map.const';
import {
  BACKEND_UNREACHABLE_MESSAGE,
  BATTERY_FORMAT,
  DEBUG_TIME_FORMAT,
  DISTANCE_FORMAT,
  EVENT_TIME_FORMAT,
  FLAT_SLOPE_LABEL,
  FOLLOW_BOTTOM_PX,
  HEADING_FORMAT,
  JOURNAL_VIEW_LABEL,
  MISSION_STATUS_LABEL,
  PATROL_LABEL,
  SILENT_AFTER_ROUNDS,
  TRAJECTORY_LABEL,
} from '@app/constants/const/mission.const';
import {
  DEGREES_PER_RADIAN,
  POSITION_FORMAT,
  ROBOT_STATUS_LABEL,
  SLOPE_LABEL,
  STATUS_FOR_STATE,
} from '@app/constants/const/robot.const';
import {
  TRAJECTORY_BLOCKED_EVENT,
  TRAJECTORY_BLOCKED_LABEL,
} from '@app/constants/const/trajectory.const';
import {
  ALERT_EVENT_PREFIX,
  SAFETY_CAUSE_LABEL,
  formatPosition,
} from '@app/constants/const/safety-alert.const';
import { DEFAULT_SEMANTIC_META, SEMANTIC_CATEGORY_MAP } from '@app/constants/const/semantic.const';
import {
  DebugLogRow,
  DebugLogSample,
  DebugLogUpdate,
} from '@app/constants/interfaces/debug-log.interface';
import { MapUpdate } from '@app/constants/interfaces/map-update.interface';
import { MissionEvent } from '@app/constants/interfaces/mission-event.interface';
import { MissionLog } from '@app/constants/interfaces/mission-log.interface';
import { PatrolSnapshot } from '@app/constants/interfaces/patrol.interface';
import { RobotTimeline } from '@app/constants/interfaces/robot-timeline.interface';
import { ContractState } from '@app/constants/types/contract-state.type';
import { JournalView } from '@app/constants/types/journal-view.type';
import { MissionEventName } from '@app/constants/types/mission-event-name.type';
import { MissionKind } from '@app/constants/types/mission-kind.type';
import { MissionStatus } from '@app/constants/types/mission-status.type';
import { SafetyCause } from '@app/constants/types/safety-cause.type';
import { MissionHistoryService } from '@app/services/mission-history.service';
import { formatDuration } from '@app/utils/duration';
import { isInsideMap, toMapPercent } from '@app/utils/map-geometry';

@Component({
  selector: 'app-mission-detail',
  imports: [DatePipe, DecimalPipe, KeyValuePipe, PatrolGallery, SemanticMarker, UpperCasePipe],
  templateUrl: './mission-detail.html',
  styleUrl: './mission-detail.scss',
})
export class MissionDetail {
  private readonly missionHistory = inject(MissionHistoryService);
  private readonly injector = inject(Injector);

  readonly log = input.required<Resource<MissionLog | undefined>>();
  readonly map = input.required<Resource<MapUpdate | null | undefined>>();
  readonly snapshots = input<Resource<PatrolSnapshot[] | undefined>>();

  protected readonly patrolKind = MissionKind.Patrol;

  protected readonly patrolSnapshots = computed(() => {
    const snapshots = this.snapshots();
    return snapshots?.hasValue() ? snapshots.value() : undefined;
  });

  protected readonly entry = computed(() => {
    const log = this.log();
    return log.hasValue() ? log.value() : undefined;
  });

  protected readonly timelines = computed<RobotTimeline[]>(() => {
    const entry = this.entry();
    if (entry === undefined) {
      return [];
    }
    const robots = [...new Set([...entry.robots, ...entry.events.map((event) => event.robot)])];
    return robots.map((robot) => ({
      robot,
      events: entry.events.filter((event) => event.robot === robot),
    }));
  });

  protected readonly semanticEntries = computed(() =>
    (this.entry()?.semanticObjects ?? []).map((object) => ({
      object,
      meta: SEMANTIC_CATEGORY_MAP.get(object.category) ?? DEFAULT_SEMANTIC_META,
    })),
  );

  // The event log shows the state changes first; every robot's report each second (R.C.1) is the closer look.
  protected readonly journalView = signal(JournalView.Transitions);
  // The robot whose reports are shown, null for all of them.
  protected readonly debugRobot = signal<string | null>(null);
  // The 1 Hz log can hold thousands of rows: fetched only once the operator first asks for it, then kept.
  private readonly debugLogOpened = signal(false);

  protected readonly debugLog = rxResource({
    params: () => (this.debugLogOpened() ? this.entry()?.id : undefined),
    stream: ({ params }) => this.missionHistory.debugLog(params),
  });

  // The rounds the socket brought since the log was fetched: the table follows a running mission each second.
  private readonly liveSamples = signal<DebugLogSample[]>([]);
  private readonly debugTableWrap = viewChild<ElementRef<HTMLElement>>('debugTableWrap');

  private readonly debugSamples = computed(() => {
    if (!this.debugLog.hasValue()) {
      return [];
    }
    const fetched = this.debugLog.value().samples;
    const fetchedUntil = fetched.at(-1)?.at ?? '';
    // A round that came in while the log was fetched is in both: kept once.
    return [...fetched, ...this.liveSamples().filter((sample) => sample.at > fetchedUntil)];
  });

  // Each report, marked when its robot's state differs from its previous one: where the transitions are.
  protected readonly debugRows = computed<DebugLogRow[]>(() => {
    if (!this.debugLog.hasValue()) {
      return [];
    }
    const lastState = new Map<string, ContractState>();
    const rows = this.debugSamples().map((sample) => {
      const previous = lastState.get(sample.robot);
      lastState.set(sample.robot, sample.state);
      return { sample, transition: previous !== undefined && previous !== sample.state };
    });
    const robot = this.debugRobot();
    return robot === null ? rows : rows.filter((row) => row.sample.robot === robot);
  });

  constructor() {
    this.missionHistory.debugLogUpdates
      .pipe(takeUntilDestroyed())
      .subscribe((rounds) => this.addLiveRound(rounds));
    // After a missed stretch (socket reconnected) or a mission's end, the saved log is the reference.
    effect(() => {
      if (this.missionHistory.changes() > 0 && untracked(this.debugLogOpened)) {
        untracked(() => this.debugLog.reload());
      }
    });
    // A running mission's table opens on its latest second.
    effect(() => {
      const wrap = this.debugTableWrap()?.nativeElement;
      const entry = untracked(this.entry);
      if (wrap !== undefined && entry !== undefined && this.isRunning(entry.status)) {
        this.scrollToEnd(wrap);
      }
    });
  }

  protected readonly savedMap = computed(() => {
    const map = this.map();
    return map.hasValue() ? map.value() : undefined;
  });

  // The objects of interest drawn on the final map where they were found, as on the live map (R.F.17).
  protected readonly semanticMarkers = computed(() => {
    const map = this.savedMap();
    if (!map) {
      return [];
    }
    return this.semanticEntries()
      .map((entry) => ({ ...entry, point: toMapPercent(map, entry.object.x, entry.object.y) }))
      .filter((marker) => isInsideMap(marker.point));
  });

  protected readonly formatDuration = formatDuration;
  protected readonly unreachableMessage = BACKEND_UNREACHABLE_MESSAGE;
  protected readonly eventTimeFormat = EVENT_TIME_FORMAT;
  protected readonly distanceFormat = DISTANCE_FORMAT;
  protected readonly statusLabel = MISSION_STATUS_LABEL;
  protected readonly debugTimeFormat = DEBUG_TIME_FORMAT;
  protected readonly batteryFormat = BATTERY_FORMAT;
  protected readonly positionFormat = POSITION_FORMAT;
  protected readonly headingFormat = HEADING_FORMAT;
  protected readonly journalViews = Object.values(JournalView);
  protected readonly journalViewLabel = JOURNAL_VIEW_LABEL;
  protected readonly everySecond = JournalView.EverySecond;

  protected showJournal(view: JournalView): void {
    this.journalView.set(view);
    if (view === JournalView.EverySecond) {
      this.debugLogOpened.set(true);
    }
  }

  private addLiveRound(rounds: DebugLogUpdate[]): void {
    const round = rounds.find((update) => update.missionId === this.entry()?.id);
    if (round === undefined || !this.debugLog.hasValue()) {
      return;
    }
    const fetchedUntil = this.debugLog.value().samples.at(-1)?.at ?? '';
    const wrap = this.debugTableWrap()?.nativeElement;
    // Only an operator already at the bottom is carried along: one reading higher up stays in place.
    const following =
      wrap !== undefined &&
      wrap.scrollHeight - wrap.scrollTop - wrap.clientHeight < FOLLOW_BOTTOM_PX;
    this.liveSamples.update((samples) => [
      ...samples.filter((sample) => sample.at > fetchedUntil),
      ...round.samples,
    ]);
    if (following) {
      this.scrollToEnd(wrap);
    }
  }

  private scrollToEnd(wrap: HTMLElement): void {
    afterNextRender(
      () => {
        wrap.scrollTop = wrap.scrollHeight;
      },
      { injector: this.injector },
    );
  }

  protected debugLogUrl(id: number): string {
    return this.missionHistory.debugLogUrl(id, this.debugRobot());
  }

  protected debugLogFileName(id: number): string {
    const robot = this.debugRobot();
    return `mission_${id}${robot === null ? '' : `_${robot}`}_debug.json`;
  }

  protected degrees(radians: number): number {
    return radians * DEGREES_PER_RADIAN;
  }

  // A robot whose last report is older than a few rounds was offline or cut off at that time.
  protected isSilent(sample: DebugLogSample): boolean {
    const period = this.debugLog.hasValue() ? this.debugLog.value().periodSec : 0;
    return sample.silentFor > period * SILENT_AFTER_ROUNDS;
  }

  protected slopeLabel(sample: DebugLogSample): string {
    return SLOPE_LABEL[sample.slope] || FLAT_SLOPE_LABEL;
  }

  protected trajectoryLabel(sample: DebugLogSample): string {
    const trajectory = sample.trajectory;
    if (trajectory === null) {
      return '';
    }
    const kind = trajectory.patrol ? PATROL_LABEL : TRAJECTORY_LABEL;
    return `${kind} ${trajectory.status} ${trajectory.waypoint}/${trajectory.waypointCount}`;
  }

  // An alert among the events is spelled out, a robot state named as on the dashboard.
  protected eventLabel(event: MissionEventName): string {
    if (event === TRAJECTORY_BLOCKED_EVENT) {
      return TRAJECTORY_BLOCKED_LABEL;
    }
    const cause = this.alertCause(event);
    if (cause !== undefined) {
      return SAFETY_CAUSE_LABEL[cause];
    }
    const status = STATUS_FOR_STATE.get(event as ContractState);
    return status === undefined ? event : ROBOT_STATUS_LABEL[status];
  }

  // Where an alert's hazard is, or why a robot went to ERROR; empty for the rest.
  protected eventDetail(event: MissionEvent): string {
    if (event.position) {
      return `près de ${formatPosition(event.position)}`;
    }
    return event.reason ? `(${event.reason})` : '';
  }

  // A state is coloured like its status on the dashboard.
  protected eventClass(event: MissionEventName): string {
    return this.alertCause(event) === undefined && event !== TRAJECTORY_BLOCKED_EVENT
      ? `status-${STATUS_FOR_STATE.get(event as ContractState)}`
      : 'event-alert';
  }

  private alertCause(event: MissionEventName): SafetyCause | undefined {
    return event.startsWith(ALERT_EVENT_PREFIX)
      ? (event.slice(ALERT_EVENT_PREFIX.length) as SafetyCause)
      : undefined;
  }

  protected isRunning(status: MissionStatus): boolean {
    return status === MissionStatus.Starting || status === MissionStatus.InProgress;
  }

  protected hasDistances(distances: Record<string, number>): boolean {
    return Object.keys(distances).length > 0;
  }

  protected pgmUrl(id: number): string {
    return this.missionHistory.mapPgmUrl(id);
  }

  protected yamlUrl(id: number): string {
    return this.missionHistory.mapYamlUrl(id);
  }

  protected pngUrl(id: number): string {
    return this.missionHistory.mapPngUrl(id);
  }

  protected jpgUrl(id: number): string {
    return this.missionHistory.mapJpgUrl(id);
  }

  protected distanceShare(distances: Record<string, number>, distance: number): number {
    const longest = Math.max(...Object.values(distances));
    return longest > 0 ? (distance / longest) * FULL_PERCENT : 0;
  }
}
