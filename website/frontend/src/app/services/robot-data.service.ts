import { Injectable, computed, signal } from '@angular/core';
import { ROBOTS, SELECTABLE_STATUSES } from '@app/constants/const/robot.const';
import { RobotStat } from '@app/constants/interfaces/robot-stat.interface';

@Injectable({ providedIn: 'root' })
export class RobotDataService {
  private readonly selectedIds = signal(new Set<string>());

  readonly selectedCount = computed(() => this.selectedIds().size);

  readonly selectedNames = computed(() =>
    ROBOTS.filter((robot) => this.selectedIds().has(robot.id)).map((robot) => robot.name),
  );

  readonly selectedIdList = computed(() => [...this.selectedIds()]);

  getAll(): RobotStat[] {
    return ROBOTS;
  }

  getById(id: string): RobotStat | undefined {
    return ROBOTS.find((robot) => robot.id === id);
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
