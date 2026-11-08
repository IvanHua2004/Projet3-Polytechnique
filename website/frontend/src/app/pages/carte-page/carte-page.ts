import { Component, computed, inject, signal } from '@angular/core';
import { DashboardHeader } from '@app/components/dashboard-header/dashboard-header';
import { ObstaclePalette } from '@app/components/obstacle-palette/obstacle-palette';
import { PageShell } from '@app/components/page-shell/page-shell';
import { FULL_PERCENT, GRID_SPACING_M } from '@app/constants/const/map.const';
import { OBSTACLE_DRAG_TYPE } from '@app/constants/const/obstacle.const';
import { ROBOT_STATUS_LABEL, STATUS_FOR_STATE } from '@app/constants/const/robot.const';
import { RobotStatus } from '@app/constants/types/robot-status.type';
import { MapDataService } from '@app/services/map-data.service';
import { ObstacleService } from '@app/services/obstacle.service';
import { RobotDataService } from '@app/services/robot-data.service';
import { RobotSocketService } from '@app/services/robot-socket.service';
import {
  fromMapPercent,
  gridLines,
  isInsideMap,
  lengthOnMap,
  toMapPercent,
} from '@app/utils/map-geometry';

@Component({
  selector: 'app-carte-page',
  imports: [DashboardHeader, ObstaclePalette, PageShell],
  templateUrl: './carte-page.html',
  styleUrl: './carte-page.scss',
})
export class CartePage {
  private readonly robotData = inject(RobotDataService);
  private readonly robotSocket = inject(RobotSocketService);
  private readonly obstacleData = inject(ObstacleService);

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
        robot.position ? [{ robot, point: toMapPercent(map, robot.position.x, robot.position.y) }] : [],
      )
      .filter((marker) => isInsideMap(marker.point));
  });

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
    if (this.editing() && !target.closest('.robot-marker, .placed-obstacle')) {
      this.placeAt(event, frame);
    }
  }

  private placeAt(event: MouseEvent, frame: HTMLElement): void {
    const map = this.map();
    if (!map) {
      return;
    }
    const rect = frame.getBoundingClientRect();
    const point = {
      left: ((event.clientX - rect.left) / rect.width) * FULL_PERCENT,
      top: ((event.clientY - rect.top) / rect.height) * FULL_PERCENT,
    };
    if (!isInsideMap(point)) {
      return;
    }
    const { x, y } = fromMapPercent(map, point);
    this.obstacleData.place(x, y);
  }
}
