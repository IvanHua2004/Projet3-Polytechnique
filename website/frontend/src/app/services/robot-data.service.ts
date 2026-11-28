import { HttpClient } from '@angular/common/http';
import { Injectable, computed, inject, signal } from '@angular/core';
import { ApiEndpoint } from '@app/constants/const/api.const';
import {
  MISSION_STATUSES,
  SELECTABLE_STATUSES,
  STATUS_FOR_STATE,
} from '@app/constants/const/robot.const';
import { RobotPosition } from '@app/constants/interfaces/robot-position.interface';
import { RobotStat } from '@app/constants/interfaces/robot-stat.interface';
import { RobotSummary } from '@app/constants/interfaces/robot-summary.interface';
import { RobotStatus } from '@app/constants/types/robot-status.type';
import { environment } from '@environments/environment';

@Injectable({ providedIn: 'root' })
export class RobotDataService {
  private readonly http = inject(HttpClient);
  private readonly robots = signal<RobotStat[]>([]);
  private readonly selectedIds = signal(new Set<string>());
  private readonly fetchFailed = signal(false);

  readonly all = this.robots.asReadonly();
  readonly loadFailed = this.fetchFailed.asReadonly();

  readonly selectedCount = computed(() => this.selectedIds().size);

  readonly selectedNames = computed(() =>
    this.robots()
      .filter((robot) => this.selectedIds().has(robot.id))
      .map((robot) => robot.name),
  );

  readonly selectedIdList = computed(() => [...this.selectedIds()]);

  readonly missionInProgress = computed(() =>
    this.robots().some((robot) => MISSION_STATUSES.includes(robot.status)),
  );

  constructor() {
    this.reload();
  }

  reload(): void {
    this.http
      .get<{ robots: RobotSummary[] }>(`${environment.apiUrl}${ApiEndpoint.Robots}`)
      .subscribe({
        next: ({ robots }) => {
          this.fetchFailed.set(false);
          this.robots.set(robots.map((robot) => this.toRobotStat(robot)));
        },
        error: () => {
          this.fetchFailed.set(true);
          this.robots.set([]);
        },
      });
  }

  getById(id: string): RobotStat | undefined {
    return this.robots().find((robot) => robot.id === id);
  }

  setStatus(id: string, status: RobotStatus): void {
    this.robots.update((current) =>
      current.map((robot) => (robot.id === id ? { ...robot, status } : robot)),
    );
  }

  setPositions(positions: RobotPosition[]): void {
    this.robots.update((current) =>
      current.map((robot) => {
        const position = positions.find((candidate) => candidate.id === robot.id);
        return {
          ...robot,
          position: position ?? null,
          distanceToHome: position?.distanceToHome ?? robot.distanceToHome,
        };
      }),
    );
  }

  setBattery(id: string, battery: number | null): void {
    this.robots.update((current) =>
      current.map((robot) =>
        robot.id === id ? { ...robot, battery: battery !== null ? Math.round(battery) : 0 } : robot,
      ),
    );
  }

  isSelectable(robot: RobotStat): boolean {
    return !this.missionInProgress() && SELECTABLE_STATUSES.includes(robot.status);
  }

  isSelected(id: string): boolean {
    return this.selectedIds().has(id);
  }

  toggleSelect(robot: RobotStat): void {
    if (!this.isSelectable(robot)) {
      return;
    }
    this.selectedIds.update((current) => {
      const next = new Set(current);
      if (next.has(robot.id)) {
        next.delete(robot.id);
      } else {
        next.add(robot.id);
      }
      return next;
    });
  }

  clearSelection(): void {
    this.selectedIds.set(new Set());
  }

  private toRobotStat(robot: RobotSummary): RobotStat {
    return {
      id: robot.id,
      name: robot.id,
      status: STATUS_FOR_STATE.get(robot.state) ?? RobotStatus.Offline,
      battery: Math.round(robot.battery ?? 0),
      distanceToHome: robot.distanceToHome ?? null,
      zone: '-',
      mission: null,
      timeRemainingMin: null,
      position: null,
      obstacles: [],
    };
  }
}
