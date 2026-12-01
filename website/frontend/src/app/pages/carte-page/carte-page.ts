import { Component, computed, effect, inject, signal } from '@angular/core';
import { DashboardHeader } from '@app/components/dashboard-header/dashboard-header';
import { GeofencePanel } from '@app/components/geofence-panel/geofence-panel';
import { ObstaclePalette } from '@app/components/obstacle-palette/obstacle-palette';
import { TrajectoryPlanner } from '@app/components/trajectory-planner/trajectory-planner';
import { PageShell } from '@app/components/page-shell/page-shell';
import { SemanticMarker } from '@app/components/semantic-marker/semantic-marker';
import { GEOFENCE_WAYPOINT_MARGIN_M } from '@app/constants/const/geofence.const';
import { FULL_PERCENT, GRID_SPACING_M } from '@app/constants/const/map.const';
import { OBSTACLE_DRAG_TYPE, OBSTACLE_MODEL_LABEL } from '@app/constants/const/obstacle.const';
import { LEGEND_STATUSES, ROBOT_STATUS_LABEL, SLOPE_LABEL } from '@app/constants/const/robot.const';
import {
  DEFAULT_SEMANTIC_META,
  SEMANTIC_CATEGORIES,
  SEMANTIC_CATEGORY_MAP,
} from '@app/constants/const/semantic.const';
import { Geofence } from '@app/constants/interfaces/geofence.interface';
import { MapUpdate } from '@app/constants/interfaces/map-update.interface';
import { RobotStat } from '@app/constants/interfaces/robot-stat.interface';
import {
  TrajectoryMode,
  TrajectoryStatus,
  Waypoint,
} from '@app/constants/interfaces/trajectory.interface';
import { GeofenceService } from '@app/services/geofence.service';
import { MapDataService } from '@app/services/map-data.service';
import { ObstacleService } from '@app/services/obstacle.service';
import { RobotDataService } from '@app/services/robot-data.service';
import { RobotSocketService } from '@app/services/robot-socket.service';
import { SemanticObjectService } from '@app/services/semantic-object.service';
import { TrajectoryService } from '@app/services/trajectory.service';
import {
  MapPoint,
  MapRect,
  clampRectToMap,
  clampToMap,
  fromMapPercent,
  gridLines,
  isInsideMap,
  lengthOnMap,
  toMapPercent,
  zoneOnMap,
} from '@app/utils/map-geometry';

@Component({
  selector: 'app-carte-page',
  imports: [DashboardHeader, GeofencePanel, ObstaclePalette, PageShell, SemanticMarker, TrajectoryPlanner],
  templateUrl: './carte-page.html',
  styleUrl: './carte-page.scss',
})
export class CartePage {
  private readonly robotData = inject(RobotDataService);
  private readonly robotSocket = inject(RobotSocketService);
  private readonly obstacleData = inject(ObstacleService);
  private readonly semanticObjectData = inject(SemanticObjectService);
  private readonly trajectoryData = inject(TrajectoryService);
  private readonly geofenceData = inject(GeofenceService);

  protected readonly map = inject(MapDataService).current;
  protected readonly robots = this.robotData.all;
  protected readonly isSelected = this.robotData.isSelected.bind(this.robotData);
  protected readonly isSelectable = this.robotData.isSelectable.bind(this.robotData);
  protected readonly toggleSelect = this.robotData.toggleSelect.bind(this.robotData);
  protected readonly slopeLabel = SLOPE_LABEL;
  protected readonly legendEntries = LEGEND_STATUSES.map(
    (status) => [status, ROBOT_STATUS_LABEL[status]] as const,
  );
  protected readonly gridSpacingM = GRID_SPACING_M;

  protected readonly editing = signal(false);
  protected readonly placedObstacles = this.obstacleData.all;
  protected readonly semanticObjects = this.semanticObjectData.all;
  protected readonly semanticCategories = SEMANTIC_CATEGORIES;
  protected readonly planning = this.trajectoryData.planning;
  protected readonly plannedRobotId = this.trajectoryData.plannedRobotId;
  protected readonly mode = this.trajectoryData.mode;
  protected readonly trajectoryMode = TrajectoryMode;

  protected readonly drawingZone = this.geofenceData.drawing;

  protected readonly zoneSuspended = this.geofenceData.suspended;
  protected readonly zoneRect = computed(() => this.onMap(this.geofenceData.current()));
  protected readonly draftZoneRect = computed(() => this.onMap(this.geofenceData.draft()));
  // The whole map minus the zone (evenodd), to shade the outside.
  protected readonly outsideZone = computed(() => {
    const zone = this.zoneRect();
    return zone
      ? `M0 0H${FULL_PERCENT}V${FULL_PERCENT}H0Z M${zone.left} ${zone.top}v${zone.height}h${zone.width}v${-zone.height}Z`
      : null;
  });

  protected readonly canPlaceWaypoints = computed(() => {
    const robotId = this.plannedRobotId();
    return (
      this.planning() &&
      this.trajectoryData.canReceive(this.robots().find((robot) => robot.id === robotId))
    );
  });

  protected readonly draftPaths = computed(() => {
    const map = this.map();
    if (!map || !this.planning() || this.mode() !== TrajectoryMode.Waypoints) {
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

  protected readonly candidatePaths = computed(() => {
    const map = this.map();
    const robotId = this.plannedRobotId();
    const plan = this.trajectoryData.plan();
    if (!map || !this.planning() || this.mode() !== TrajectoryMode.Destination) {
      return [];
    }
    const start = this.robots().find((robot) => robot.id === robotId)?.position ?? null;
    return plan.paths
      .map((path, index) => {
        const points = path.waypoints.map((point) => toMapPercent(map, point.x, point.y));
        const chosen = path.id === plan.chosenId;
        return {
          id: path.id,
          number: index + 1,
          chosen,
          dimmed: plan.chosenId !== null && !chosen,
          line: this.polyline(start, map, points),
          label: points[Math.floor(points.length / 2)],
        };
      })
      .sort((first, second) => Number(first.chosen) - Number(second.chosen));
  });

  protected readonly destinationMarker = computed(() => {
    const map = this.map();
    const destination = this.trajectoryData.destination();
    return map && destination && this.planning() && this.mode() === TrajectoryMode.Destination
      ? toMapPercent(map, destination.x, destination.y)
      : null;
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
      if (trajectory.mode === TrajectoryMode.Destination) {
        return {
          id: trajectory.id,
          toDestination: true,
          blocked,
          current: trajectory.waypointIndex,
          line: this.polyline(position, map, remaining),
          currentLine: null,
          points: [],
          destination: points[points.length - 1] ?? null,
        };
      }
      return {
        id: trajectory.id,
        toDestination: false,
        blocked,
        current: trajectory.waypointIndex,
        line: this.polyline(blocked ? position : null, map, blocked ? points : remaining),
        currentLine:
          blocked || !position ? null : this.polyline(position, map, remaining.slice(0, 1)),
        points,
        destination: null,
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
    return this.semanticObjects()
      .map((object) => ({
        object,
        meta: SEMANTIC_CATEGORY_MAP.get(object.category) ?? DEFAULT_SEMANTIC_META,
        point: toMapPercent(map, object.x, object.y),
      }))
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
        title: obstacle.model
          ? `${OBSTACLE_MODEL_LABEL.get(obstacle.model) ?? obstacle.model} (${obstacle.name})`
          : obstacle.name,
      }))
      .filter((marker) => isInsideMap(marker.point));
  });

  constructor() {
    // The header's « Nouvelle trajectoire » turns planning on from outside: keep the tools exclusive.
    effect(() => {
      if (this.planning()) {
        this.editing.set(false);
        this.geofenceData.setDrawing(false);
      }
    });
  }

  protected toggleEditing(): void {
    this.editing.update((editing) => !editing);
    this.obstacleData.clearResult();
    if (this.editing()) {
      this.trajectoryData.setPlanning(false);
      this.geofenceData.setDrawing(false);
    }
  }

  protected togglePlanning(): void {
    if (this.planning()) {
      this.trajectoryData.setPlanning(false);
    } else {
      this.trajectoryData.setPlanning(true);
      this.editing.set(false);
      this.geofenceData.setDrawing(false);
    }
  }

  protected toggleZone(): void {
    if (this.zoneSuspended()) {
      return;
    }
    const drawing = !this.drawingZone();
    this.geofenceData.setDrawing(drawing);
    if (drawing) {
      this.editing.set(false);
      this.trajectoryData.setPlanning(false);
    }
  }

  protected startZone(event: PointerEvent, frame: HTMLElement): void {
    const target = event.target as HTMLElement;
    if (
      !this.drawingZone() ||
      event.button !== 0 ||
      !event.isPrimary ||
      target.closest('.robot-marker')
    ) {
      return;
    }
    const point = this.worldPointAt(event, frame);
    if (point) {
      event.preventDefault();
      frame.setPointerCapture?.(event.pointerId);
      this.geofenceData.startDraft(point);
    }
  }

  protected dragZone(event: PointerEvent, frame: HTMLElement): void {
    const point =
      event.isPrimary && this.geofenceData.dragging()
        ? this.worldPointAt(event, frame, true)
        : null;
    if (point) {
      this.geofenceData.extendDraft(point);
    }
  }

  protected endZone(event: PointerEvent, frame: HTMLElement): void {
    if (event.isPrimary && this.geofenceData.dragging()) {
      this.geofenceData.endDraft(this.worldPointAt(event, frame, true));
    }
  }

  // Cancelled by the browser: the rectangle stays as the last move left it.
  protected stopZone(): void {
    this.geofenceData.endDraft(null);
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

  protected choosePath(pathId: string, event: Event): void {
    event.stopPropagation();
    this.trajectoryData.choosePath(pathId);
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
    if (target.closest('.robot-marker, .candidate-hit, .candidate-label')) {
      return;
    }
    if (this.editing()) {
      if (!target.closest('.placed-obstacle')) {
        this.placeAt(event, frame);
      }
    } else if (this.canPlaceWaypoints() && !target.closest('.waypoint')) {
      const point = this.worldPointAt(event, frame);
      if (!point) {
        return;
      }
      const destination = this.mode() === TrajectoryMode.Destination;
      if (!this.geofenceData.allows(point)) {
        const refused = destination ? 'Destination refusée' : 'Point refusé';
        this.trajectoryData.refuse(
          `${refused} : hors de la zone de sécurité, ou à moins de ${GEOFENCE_WAYPOINT_MARGIN_M} m de son bord`,
        );
      } else if (destination) {
        this.trajectoryData.chooseDestination(point);
      } else {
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

  // Off the map: nothing, or with clamp the nearest edge.
  private worldPointAt(event: MouseEvent, frame: HTMLElement, clamp = false): Waypoint | null {
    const map = this.map();
    if (!map) {
      return null;
    }
    const rect = frame.getBoundingClientRect();
    const point = {
      left: ((event.clientX - rect.left) / rect.width) * FULL_PERCENT,
      top: ((event.clientY - rect.top) / rect.height) * FULL_PERCENT,
    };
    if (clamp) {
      return fromMapPercent(map, clampToMap(point));
    }
    return isInsideMap(point) ? fromMapPercent(map, point) : null;
  }

  private onMap(zone: Geofence | null): MapRect | null {
    const map = this.map();
    return map && zone ? clampRectToMap(zoneOnMap(map, zone)) : null;
  }

  private polyline(start: Waypoint | null, map: MapUpdate, points: MapPoint[]): string {
    const all = start ? [toMapPercent(map, start.x, start.y), ...points] : points;
    return all.map((point) => `${point.left},${point.top}`).join(' ');
  }
}
