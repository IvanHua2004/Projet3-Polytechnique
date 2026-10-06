import { Component, computed, inject } from '@angular/core';
import { DashboardHeader } from '@app/components/dashboard-header/dashboard-header';
import { PageShell } from '@app/components/page-shell/page-shell';
import { ROBOT_STATUS_LABEL } from '@app/constants/const/robot.const';
import { RobotStatus } from '@app/constants/types/robot-status.type';
import { RobotDataService } from '@app/services/robot-data.service';

@Component({
  selector: 'app-carte-page',
  imports: [DashboardHeader, PageShell],
  templateUrl: './carte-page.html',
  styleUrl: './carte-page.scss',
})
export class CartePage {
  private readonly robotData = inject(RobotDataService);

  protected readonly robots = this.robotData.all;
  protected readonly isSelected = this.robotData.isSelected.bind(this.robotData);
  protected readonly isSelectable = this.robotData.isSelectable.bind(this.robotData);
  protected readonly toggleSelect = this.robotData.toggleSelect.bind(this.robotData);
  protected readonly obstacles = computed(() => this.robots().flatMap((robot) => robot.obstacles));
  protected readonly legendEntries = Object.entries(ROBOT_STATUS_LABEL) as [RobotStatus, string][];
}
