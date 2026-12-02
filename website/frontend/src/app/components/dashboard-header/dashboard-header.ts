import { DatePipe } from '@angular/common';
import { Component, inject } from '@angular/core';
import { RouterLink, RouterLinkActive } from '@angular/router';
import { CommandBox } from '@app/components/command-box/command-box';
import { TrajectoryAlert } from '@app/components/trajectory-alert/trajectory-alert';
import { NAV_TABS } from '@app/constants/const/navigation.const';
import {
  ALERT_TIME_FORMAT,
  SAFETY_CAUSE_LABEL,
  formatPosition,
} from '@app/constants/const/safety-alert.const';
import { RobotDataService } from '@app/services/robot-data.service';
import { RobotSocketService } from '@app/services/robot-socket.service';
import { SafetyAlertService } from '@app/services/safety-alert.service';

@Component({
  selector: 'app-dashboard-header',
  imports: [DatePipe, RouterLink, RouterLinkActive, TrajectoryAlert, CommandBox],
  templateUrl: './dashboard-header.html',
  styleUrl: './dashboard-header.scss',
})
export class DashboardHeader {
  private readonly robotData = inject(RobotDataService);
  // Every page has this header, so the live feed runs whichever page is opened first.
  private readonly robotSocket = inject(RobotSocketService);
  private readonly safetyAlerts = inject(SafetyAlertService);

  protected readonly tabs = NAV_TABS;
  protected readonly connected = this.robotSocket.connected;
  protected readonly loadFailed = this.robotData.loadFailed;
  protected readonly alerts = this.safetyAlerts.active;
  protected readonly causeLabel = SAFETY_CAUSE_LABEL;
  protected readonly alertTimeFormat = ALERT_TIME_FORMAT;
  protected readonly formatPosition = formatPosition;

  protected retry(): void {
    this.robotData.reload();
  }

  protected dismiss(id: number): void {
    this.safetyAlerts.dismiss(id);
  }
}
