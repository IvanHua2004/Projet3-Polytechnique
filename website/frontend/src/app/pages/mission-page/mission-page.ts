import { Component, inject } from '@angular/core';
import { DashboardHeader } from '../../components/dashboard-header/dashboard-header';
import { PageShell } from '../../components/page-shell/page-shell';
import { MISSION_STATUS_LABEL, MissionDataService } from '../../services/mission-data.service';

@Component({
  selector: 'app-mission-page',
  imports: [DashboardHeader, PageShell],
  templateUrl: './mission-page.html',
  styleUrl: './mission-page.scss',
})
export class MissionPage {
  private readonly missionData = inject(MissionDataService);

  protected readonly statusLabel = MISSION_STATUS_LABEL;
  protected readonly missions = this.missionData.all;
}
