import { Component, computed, inject } from '@angular/core';
import { DashboardHeader } from '@app/components/dashboard-header/dashboard-header';
import { PageShell } from '@app/components/page-shell/page-shell';
import { GRID_SPACING_M } from '@app/constants/const/map.const';
import { ROBOT_STATUS_LABEL, STATUS_FOR_STATE } from '@app/constants/const/robot.const';
import { RobotStatus } from '@app/constants/types/robot-status.type';
import { MapDataService } from '@app/services/map-data.service';
import { RobotDataService } from '@app/services/robot-data.service';
import { RobotSocketService } from '@app/services/robot-socket.service';
import { gridLines, isInsideMap, toMapPercent } from '@app/utils/map-geometry';

@Component({
  selector: 'app-carte-page',
  imports: [DashboardHeader, PageShell],
  templateUrl: './carte-page.html',
  styleUrl: './carte-page.scss',
})
export class CartePage {
  private readonly robotData = inject(RobotDataService);
  private readonly robotSocket = inject(RobotSocketService);

  protected readonly map = inject(MapDataService).current;
  protected readonly robots = this.robotData.all;
  protected readonly isSelected = this.robotData.isSelected.bind(this.robotData);
  protected readonly isSelectable = this.robotData.isSelectable.bind(this.robotData);
  protected readonly toggleSelect = this.robotData.toggleSelect.bind(this.robotData);
  protected readonly obstacles = computed(() => this.robots().flatMap((robot) => robot.obstacles));
  // Only the statuses a robot can report, in the order the robot list shows them.
  protected readonly legendEntries = (
    Object.entries(ROBOT_STATUS_LABEL) as [RobotStatus, string][]
  ).filter(([status]) => [...STATUS_FOR_STATE.values()].includes(status));
  protected readonly gridSpacingM = GRID_SPACING_M;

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
}
