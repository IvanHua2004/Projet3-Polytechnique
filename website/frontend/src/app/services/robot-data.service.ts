import { Injectable, computed, signal } from '@angular/core';

export type RobotStatus = 'online' | 'mission' | 'maintenance' | 'offline';

export interface MapMarker {
  x: number;
  y: number;
  label: string;
}

export interface RobotStat {
  id: string;
  name: string;
  status: RobotStatus;
  battery: number;
  zone: string;
  mission: string | null;
  timeRemainingMin: number | null;
  position: MapMarker;
  obstacles: MapMarker[];
}

export const ROBOT_STATUS_LABEL: Record<RobotStatus, string> = {
  online: 'En ligne',
  mission: 'En mission',
  maintenance: 'Maintenance',
  offline: 'Hors ligne',
};

const SELECTABLE_STATUSES: RobotStatus[] = ['online', 'mission'];

const ROBOTS: RobotStat[] = [
  {
    id: 'alpha-01',
    name: 'Alpha-01',
    status: 'online',
    battery: 87,
    zone: 'Zone A',
    mission: 'Patrol',
    timeRemainingMin: 10,
    position: { x: 22, y: 28, label: 'Alpha-01' },
    obstacles: [{ x: 45, y: 48, label: 'Obstacle' }],
  },
  {
    id: 'beta-02',
    name: 'Beta-02',
    status: 'mission',
    battery: 62,
    zone: 'Zone B',
    mission: 'Transport 03',
    timeRemainingMin: 22,
    position: { x: 72, y: 25, label: 'Beta-02' },
    obstacles: [],
  },
  {
    id: 'gamma-03',
    name: 'Gamma-03',
    status: 'maintenance',
    battery: 15,
    zone: 'Bay 2',
    mission: null,
    timeRemainingMin: null,
    position: { x: 68, y: 72, label: 'Gamma-03' },
    obstacles: [],
  },
  {
    id: 'delta-04',
    name: 'Delta-04',
    status: 'offline',
    battery: 0,
    zone: 'Dock',
    mission: null,
    timeRemainingMin: null,
    position: { x: 24, y: 75, label: 'Delta-04' },
    obstacles: [],
  },
];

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
