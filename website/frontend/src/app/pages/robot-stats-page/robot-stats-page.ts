import { Component, inject } from '@angular/core';
import { RouterLink } from '@angular/router';
import { DashboardHeader } from '../../components/dashboard-header/dashboard-header';
import { PageShell } from '../../components/page-shell/page-shell';
import { ROBOT_STATUS_LABEL, RobotDataService, RobotStatus } from '../../services/robot-data.service';

@Component({
  selector: 'app-robot-stats-page',
  imports: [RouterLink, DashboardHeader, PageShell],
  templateUrl: './robot-stats-page.html',
  styleUrl: './robot-stats-page.scss',
})
export class RobotStatsPage {
  private readonly robotData = inject(RobotDataService);

  protected readonly statusLabel = ROBOT_STATUS_LABEL;
  protected readonly robots = this.robotData.getAll();

  protected count(status: RobotStatus): number {
    return this.robots.filter((robot) => robot.status === status).length;
  }
}
