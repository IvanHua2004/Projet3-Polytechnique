import { Component, computed, inject, signal } from '@angular/core';
import { DashboardHeader } from '@app/components/dashboard-header/dashboard-header';
import { ObstaclePalette } from '@app/components/obstacle-palette/obstacle-palette';
import { TrajectoryPlanner } from '@app/components/trajectory-planner/trajectory-planner';
import { PageShell } from '@app/components/page-shell/page-shell';
import { FULL_PERCENT, GRID_SPACING_M } from '@app/constants/const/map.const';
import { OBSTACLE_DRAG_TYPE } from '@app/constants/const/obstacle.const';
import { ROBOT_STATUS_LABEL, STATUS_FOR_STATE } from '@app/constants/const/robot.const';
import {
  DEFAULT_SEMANTIC_META,
  SEMANTIC_CATEGORIES,
  SEMANTIC_CATEGORY_MAP,
} from '@app/constants/const/semantic.const';
import { MapUpdate } from '@app/constants/interfaces/map-update.interface';
import { RobotStat } from '@app/constants/interfaces/robot-stat.interface';
import { TrajectoryStatus, Waypoint } from '@app/constants/interfaces/trajectory.interface';
import { RobotStatus } from '@app/constants/types/robot-status.type';
import { MapDataService } from '@app/services/map-data.service';
import { ObstacleService } from '@app/services/obstacle.service';
import { RobotDataService } from '@app/services/robot-data.service';
import { RobotSocketService } from '@app/services/robot-socket.service';
import { SemanticObjectService } from '@app/services/semantic-object.service';
import { TrajectoryService } from '@app/services/trajectory.service';
import {
  MapPoint,
  fromMapPercent,
  gridLines,
  isInsideMap,
  lengthOnMap,
  toMapPercent,
} from '@app/utils/map-geometry';

@Component({
  selector: 'app-carte-page',
  imports: [DashboardHeader, ObstaclePalette, PageShell, TrajectoryPlanner],
  templateUrl: './carte-page.html',
  styleUrl: './carte-page.scss',
})
export class CartePage {
  private readonly robotData = inject(RobotDataService);
  private readonly robotSocket = inject(RobotSocketService);
  private readonly obstacleData = inject(ObstacleService);
  private readonly semanticObjectData = inject(SemanticObjectService);
  private readonly trajectoryData = inject(TrajectoryService);

  protected readonly map = inject(MapDataService).current;
  protected readonly robots = this.robotData.all;
  protected readonly isSelected = this.robotData.isSelected.bind(this.robotData);
  protected readonly isSelectable = this.robotData.isSelectable.bind(this.robotData);
  protected readonly toggleSelect = this.robotData.toggleSelect.bind(this.robotData);
  private readonly reportable = new Set(STATUS_FOR_STATE.values());
  protected readonly legendEntries = (
    Object.entries(ROBOT_STATUS_LABEL) as [RobotStatus, string][]
  ).filter(([status]) => this.reportable.has(status));
  protected readonly gridSpacingM = GRID_SPACING_M;

  protected readonly editing = signal(false);
  protected readonly placedObstacles = this.obstacleData.all;
  protected readonly semanticObjects = this.semanticObjectData.all;
  protected readonly semanticCategories = SEMANTIC_CATEGORIES;
  protected readonly hiddenCategories = signal<ReadonlySet<string>>(new Set());
  protected readonly selectedObjectId = signal<string | null>(null);
  protected readonly visibleSemanticObjects = computed(() =>
    this.semanticObjects().filter((object) => !this.hiddenCategories().has(object.category)),
  );
  protected readonly planning = this.trajectoryData.planning;
  protected readonly plannedRobotId = this.trajectoryData.plannedRobotId;

  protected readonly canPlaceWaypoints = computed(() => {
    const robotId = this.plannedRobotId();
    return (
      this.planning() &&
      this.trajectoryData.canReceive(this.robots().find((robot) => robot.id === robotId))
    );
  });

  protected readonly draftPaths = computed(() => {
    const map = this.map();
    if (!map || !this.planning()) {
      return [];
    }
    return [...this.trajectoryData.drafts()].map(([robotId, waypoints]) => {
      const robot = this.robots().find((candidate) => candidate.id === robotId);
      const points = waypoints.map((point) => toMapPercent(map, point.x, point.y));
      return {
        id: robotId,
        chosen: robotId === this.plannedRobotId(),
        line: this.polyline(robot?.position ?? null, map, points),
        points,
      };
    });
  });

  protected readonly activePaths = computed(() => {
    const map = this.map();
    if (!map) {
      return [];
    }
    return this.trajectoryData.shownOnMap().map((trajectory) => {
      const robot = this.robots().find((candidate) => candidate.id === trajectory.id);
      const blocked = trajectory.status === TrajectoryStatus.Blocked;
      const points = trajectory.waypoints.map((point) => toMapPercent(map, point.x, point.y));
      const position = robot?.position ?? null;
      const remaining = points.slice(trajectory.waypointIndex);
      return {
        id: trajectory.id,
        blocked,
        current: trajectory.waypointIndex,
        line: this.polyline(blocked ? position : null, map, blocked ? points : remaining),
        currentLine:
          blocked || !position ? null : this.polyline(position, map, remaining.slice(0, 1)),
        points,
      };
    });
  });

  protected readonly grid = computed(() => {
    const map = this.map();
    return map ? gridLines(map, GRID_SPACING_M) : { columns: [], rows: [] };
  });

  protected readonly robotMarkers = computed(() => {
    const map = this.map();
    if (!map) {
      return [];
    }
    return this.robots()
      .flatMap((robot) =>
        robot.position
          ? [{ robot, point: toMapPercent(map, robot.position.x, robot.position.y) }]
          : [],
      )
      .filter((marker) => isInsideMap(marker.point));
  });

  protected readonly semanticMarkers = computed(() => {
    const map = this.map();
    if (!map) {
      return [];
    }
    return this.visibleSemanticObjects()
      .map((object) => ({
        object,
        meta: SEMANTIC_CATEGORY_MAP.get(object.category) ?? DEFAULT_SEMANTIC_META,
        point: toMapPercent(map, object.x, object.y),
      }))
      .filter((marker) => isInsideMap(marker.point));
  });

  protected readonly semanticCatalog = computed(() =>
    this.visibleSemanticObjects().map((object) => ({
      object,
      meta: SEMANTIC_CATEGORY_MAP.get(object.category) ?? DEFAULT_SEMANTIC_META,
    })),
  );

  protected toggleCategory(category: string): void {
    this.hiddenCategories.update((hidden) => {
      const next = new Set(hidden);
      if (next.has(category)) {
        next.delete(category);
      } else {
        next.add(category);
      }
      return next;
    });
  }

  protected selectObject(id: string): void {
    this.selectedObjectId.update((current) => (current === id ? null : id));
  }

  protected readonly obstacleMarkers = computed(() => {
    const map = this.map();
    if (!map) {
      return [];
    }
    return this.placedObstacles()
      .map((obstacle) => ({
        obstacle,
        point: toMapPercent(map, obstacle.x, obstacle.y),
        extent: lengthOnMap(map, obstacle.size),
      }))
      .filter((marker) => isInsideMap(marker.point));
  });

  protected toggleEditing(): void {
    this.editing.update((editing) => !editing);
    this.obstacleData.clearResult();
    if (this.editing()) {
      this.trajectoryData.setPlanning(false);
    }
  }

  protected togglePlanning(): void {
    if (this.planning()) {
      this.trajectoryData.setPlanning(false);
    } else {
      this.trajectoryData.setPlanning(true);
      this.editing.set(false);
    }
  }

  protected clickRobot(robot: RobotStat): void {
    if (this.planning()) {
      this.trajectoryData.selectRobot(robot.id);
    } else {
      this.toggleSelect(robot);
    }
  }

  protected isHighlighted(robot: RobotStat): boolean {
    return this.planning() ? this.plannedRobotId() === robot.id : this.isSelected(robot.id);
  }

  protected allowDrop(event: DragEvent): void {
    if (this.editing() && event.dataTransfer?.types.includes(OBSTACLE_DRAG_TYPE)) {
      event.preventDefault();
      event.dataTransfer.dropEffect = 'copy';
    }
  }

  protected dropObstacle(event: DragEvent, frame: HTMLElement): void {
    if (this.editing() && event.dataTransfer?.types.includes(OBSTACLE_DRAG_TYPE)) {
      event.preventDefault();
      this.placeAt(event, frame);
    }
  }

  protected clickMap(event: MouseEvent, frame: HTMLElement): void {
    const target = event.target as HTMLElement;
    if (target.closest('.robot-marker')) {
      return;
    }
    if (this.editing()) {
      if (!target.closest('.placed-obstacle')) {
        this.placeAt(event, frame);
      }
    } else if (this.canPlaceWaypoints() && !target.closest('.waypoint')) {
      const point = this.worldPointAt(event, frame);
      if (point) {
        this.trajectoryData.addWaypoint(point);
      }
    }
  }

  private placeAt(event: MouseEvent, frame: HTMLElement): void {
    const point = this.worldPointAt(event, frame);
    if (point) {
      this.obstacleData.place(point.x, point.y);
    }
  }

  private worldPointAt(event: MouseEvent, frame: HTMLElement): Waypoint | null {
    const map = this.map();
    if (!map) {
      return null;
    }
    const rect = frame.getBoundingClientRect();
    const point = {
      left: ((event.clientX - rect.left) / rect.width) * FULL_PERCENT,
      top: ((event.clientY - rect.top) / rect.height) * FULL_PERCENT,
    };
    return isInsideMap(point) ? fromMapPercent(map, point) : null;
  }

  private polyline(start: Waypoint | null, map: MapUpdate, points: MapPoint[]): string {
    const all = start ? [toMapPercent(map, start.x, start.y), ...points] : points;
    return all.map((point) => `${point.left},${point.top}`).join(' ');
  }
}
