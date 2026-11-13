import { Component, inject } from '@angular/core';
import { RouterLink, RouterLinkActive } from '@angular/router';
import { CommandBox } from '@app/components/command-box/command-box';
import { TrajectoryAlert } from '@app/components/trajectory-alert/trajectory-alert';
import { NAV_TABS } from '@app/constants/const/navigation.const';
import { RobotDataService } from '@app/services/robot-data.service';
import { RobotSocketService } from '@app/services/robot-socket.service';

@Component({
  selector: 'app-dashboard-header',
  imports: [RouterLink, RouterLinkActive, TrajectoryAlert, CommandBox],
  templateUrl: './dashboard-header.html',
  styleUrl: './dashboard-header.scss',
})
export class DashboardHeader {
  private readonly robotData = inject(RobotDataService);
  // Every page has this header, so the live feed runs whichever page is opened first.
  private readonly robotSocket = inject(RobotSocketService);

  protected readonly tabs = NAV_TABS;
  protected readonly connected = this.robotSocket.connected;
  protected readonly loadFailed = this.robotData.loadFailed;

  protected retry(): void {
    this.robotData.reload();
  }
}
