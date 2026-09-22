import { Injectable, computed, signal } from '@angular/core';
import { ROBOTS, SELECTABLE_STATUSES } from '@app/constants/const/robot.const';
import { RobotStat } from '@app/constants/interfaces/robot-stat.interface';
import { RobotStatus } from '@app/constants/types/robot-status.type';

@Injectable({ providedIn: 'root' })
export class RobotDataService {
  private readonly robots = signal<RobotStat[]>(ROBOTS);
  private readonly selectedIds = signal(new Set<string>());

  readonly all = this.robots.asReadonly();

  readonly selectedCount = computed(() => this.selectedIds().size);

  readonly selectedNames = computed(() =>
    this.robots()
      .filter((robot) => this.selectedIds().has(robot.id))
      .map((robot) => robot.name),
  );

  readonly selectedIdList = computed(() => [...this.selectedIds()]);

  getById(id: string): RobotStat | undefined {
    return this.robots().find((robot) => robot.id === id);
  }

  setStatus(id: string, status: RobotStatus): void {
    this.robots.update((current) =>
      current.map((robot) => (robot.id === id ? { ...robot, status } : robot)),
    );
  }

  isSelectable(robot: RobotStat): boolean {
    return SELECTABLE_STATUSES.includes(robot.status);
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
}
