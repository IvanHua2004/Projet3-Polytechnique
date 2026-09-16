import { Component, inject } from '@angular/core';
import { RouterLink } from '@angular/router';
import { DashboardHeader } from '../../components/dashboard-header/dashboard-header';
import { PageShell } from '../../components/page-shell/page-shell';
import { ROBOT_STATUS_LABEL, RobotDataService, RobotStatus } from '../../services/robot-data.service';

@Component({
  selector: 'app-carte-page',
  imports: [RouterLink, DashboardHeader, PageShell],
  templateUrl: './carte-page.html',
  styleUrl: './carte-page.scss',
})
export class CartePage {
  private readonly robotData = inject(RobotDataService);

  protected readonly robots = this.robotData.getAll();
  protected readonly obstacles = this.robots.flatMap((robot) => robot.obstacles);
  protected readonly legendEntries = Object.entries(ROBOT_STATUS_LABEL) as [RobotStatus, string][];
}
