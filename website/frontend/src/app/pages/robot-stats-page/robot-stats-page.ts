import { Component, inject, signal } from '@angular/core';
import { HttpClient } from '@angular/common/http';
import { DashboardHeader } from '@app/components/dashboard-header/dashboard-header';
import { PageShell } from '@app/components/page-shell/page-shell';
import { API_ENDPOINT } from '@app/constants/const/api.const';
import { ROBOT_STATUS_LABEL } from '@app/constants/const/robot.const';
import { RobotStat } from '@app/constants/interfaces/robot-stat.interface';
import { MissionActionStatus } from '@app/constants/types/mission-action-status.type';
import { RobotStatus } from '@app/constants/types/robot-status.type';
import { MissionDataService } from '@app/services/mission-data.service';
import { RobotSocketService } from '@app/services/robot-socket.service';
import { RobotDataService } from '@app/services/robot-data.service';
import { environment } from '@environments/environment';

@Component({
  selector: 'app-robot-stats-page',
  imports: [DashboardHeader, PageShell],
  templateUrl: './robot-stats-page.html',
  styleUrl: './robot-stats-page.scss',
})
export class RobotStatsPage {
  private readonly robotData = inject(RobotDataService);
  private readonly missionData = inject(MissionDataService);
  private readonly http = inject(HttpClient);

  // Injected for its effect rather than for its value: creating it opens the
  // connection that keeps the cards below in step with what the robots report.
  private readonly robotSocket = inject(RobotSocketService);

  protected readonly missionActive = signal(false);
  protected readonly actionStatus = signal<MissionActionStatus>('idle');

  protected readonly statusLabel = ROBOT_STATUS_LABEL;
  protected readonly robots = this.robotData.all;

  protected readonly selectedCount = this.robotData.selectedCount;
  protected readonly selectedNames = this.robotData.selectedNames;

  protected count(status: RobotStatus): number {
    return this.robots().filter((robot) => robot.status === status).length;
  }

  protected isSelectable(robot: RobotStat): boolean {
    return this.robotData.isSelectable(robot);
  }

  protected isSelected(id: string): boolean {
    return this.robotData.isSelected(id);
  }

  protected toggleSelect(robot: RobotStat): void {
    this.robotData.toggleSelect(robot);
  }

  protected startMission(): void {
    if (this.selectedCount() < 2) {
      return;
    }
    const robotIds = this.robotData.selectedIdList();
    this.missionData.addMission(this.selectedNames());
    this.robotData.clearSelection();
    this.missionActive.set(true);
    this.actionStatus.set('starting');
    this.http.post(`${environment.apiUrl}${API_ENDPOINT.missionStart}`, { robots: robotIds }).subscribe({
      next: () => this.actionStatus.set('moving'),
      error: () => this.actionStatus.set('error'),
    });
  }

  protected stopMission(): void {
    this.actionStatus.set('stopping');
    const robotIds = this.robotData.selectedIdList();
    this.http.post(`${environment.apiUrl}${API_ENDPOINT.missionStop}`, { robots: robotIds }).subscribe({
      next: () => {
        this.actionStatus.set('stopped');
        this.missionActive.set(false);
      },
      error: () => this.actionStatus.set('error'),
    });
  }
}
