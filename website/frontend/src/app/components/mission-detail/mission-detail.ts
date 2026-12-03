import { DatePipe, DecimalPipe, KeyValuePipe, UpperCasePipe } from '@angular/common';
import { Component, Resource, computed, inject, input } from '@angular/core';
import { PatrolGallery } from '@app/components/patrol-gallery/patrol-gallery';
import { SemanticMarker } from '@app/components/semantic-marker/semantic-marker';
import { FULL_PERCENT } from '@app/constants/const/map.const';
import {
  BACKEND_UNREACHABLE_MESSAGE,
  DISTANCE_FORMAT,
  EVENT_TIME_FORMAT,
  MISSION_STATUS_LABEL,
} from '@app/constants/const/mission.const';
import { ROBOT_STATUS_LABEL, STATUS_FOR_STATE } from '@app/constants/const/robot.const';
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
import { MapUpdate } from '@app/constants/interfaces/map-update.interface';
import { MissionEvent } from '@app/constants/interfaces/mission-event.interface';
import { MissionLog } from '@app/constants/interfaces/mission-log.interface';
import { PatrolSnapshot } from '@app/constants/interfaces/patrol.interface';
import { RobotTimeline } from '@app/constants/interfaces/robot-timeline.interface';
import { ContractState } from '@app/constants/types/contract-state.type';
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
