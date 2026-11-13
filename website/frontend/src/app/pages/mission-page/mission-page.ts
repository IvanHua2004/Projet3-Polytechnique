import { DecimalPipe } from '@angular/common';
import { Component, inject } from '@angular/core';
import { DashboardHeader } from '@app/components/dashboard-header/dashboard-header';
import { PageShell } from '@app/components/page-shell/page-shell';
import { DISTANCE_FORMAT, MISSION_STATUS_LABEL } from '@app/constants/const/mission.const';
import { MissionDataService } from '@app/services/mission-data.service';

@Component({
  selector: 'app-mission-page',
  imports: [DecimalPipe, DashboardHeader, PageShell],
  templateUrl: './mission-page.html',
  styleUrl: './mission-page.scss',
})
export class MissionPage {
  private readonly missionData = inject(MissionDataService);

  protected readonly statusLabel = MISSION_STATUS_LABEL;
  protected readonly distanceFormat = DISTANCE_FORMAT;
  protected readonly missions = this.missionData.all;
}
