import { DatePipe, DecimalPipe, KeyValuePipe } from '@angular/common';
import { Component, Resource, computed, input } from '@angular/core';
import { FULL_PERCENT } from '@app/constants/const/map.const';
import {
  BACKEND_UNREACHABLE_MESSAGE,
  DISTANCE_FORMAT,
  EVENT_TIME_FORMAT,
  MISSION_STATUS_LABEL,
} from '@app/constants/const/mission.const';
import { STATUS_FOR_STATE } from '@app/constants/const/robot.const';
import { MapUpdate } from '@app/constants/interfaces/map-update.interface';
import { MissionLog } from '@app/constants/interfaces/mission-log.interface';
import { RobotTimeline } from '@app/constants/interfaces/robot-timeline.interface';
import { MissionStatus } from '@app/constants/types/mission-status.type';
import { formatDuration } from '@app/utils/duration';

@Component({
  selector: 'app-mission-detail',
  imports: [DatePipe, DecimalPipe, KeyValuePipe],
  templateUrl: './mission-detail.html',
  styleUrl: './mission-detail.scss',
})
export class MissionDetail {
  readonly log = input.required<Resource<MissionLog | undefined>>();
  readonly map = input.required<Resource<MapUpdate | null | undefined>>();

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

  protected readonly savedMap = computed(() => {
    const map = this.map();
    return map.hasValue() ? map.value() : undefined;
  });

  protected readonly formatDuration = formatDuration;
  protected readonly unreachableMessage = BACKEND_UNREACHABLE_MESSAGE;
  protected readonly eventTimeFormat = EVENT_TIME_FORMAT;
  protected readonly distanceFormat = DISTANCE_FORMAT;
  protected readonly statusForState = STATUS_FOR_STATE;
  protected readonly statusLabel = MISSION_STATUS_LABEL;

  protected isRunning(status: MissionStatus): boolean {
    return status === MissionStatus.Starting || status === MissionStatus.InProgress;
  }

  protected hasDistances(distances: Record<string, number>): boolean {
    return Object.keys(distances).length > 0;
  }

  protected distanceShare(distances: Record<string, number>, distance: number): number {
    const longest = Math.max(...Object.values(distances));
    return longest > 0 ? (distance / longest) * FULL_PERCENT : 0;
  }
}
