import { DatePipe } from '@angular/common';
import { Component, inject } from '@angular/core';
import { RouterLink } from '@angular/router';
import { DashboardHeader } from '@app/components/dashboard-header/dashboard-header';
import { PageShell } from '@app/components/page-shell/page-shell';
import { PatrolGallery } from '@app/components/patrol-gallery/patrol-gallery';
import { RoutePath } from '@app/constants/const/navigation.const';
import { PATROL_DATE_FORMAT } from '@app/constants/const/patrol.const';
import { TrajectoryUpdate } from '@app/constants/interfaces/trajectory.interface';
import { PatrolService } from '@app/services/patrol.service';

// The running patrol, or the last one, and the photos its robots took (R.F.29).
@Component({
  selector: 'app-patrol-page',
  imports: [DatePipe, DashboardHeader, PageShell, PatrolGallery, RouterLink],
  templateUrl: './patrol-page.html',
  styleUrl: './patrol-page.scss',
})
export class PatrolPage {
  private readonly patrolData = inject(PatrolService);

  protected readonly patrol = this.patrolData.patrol;
  protected readonly running = this.patrolData.running;
  protected readonly snapshots = this.patrolData.snapshots;
  protected readonly sending = this.patrolData.sending;
  protected readonly results = this.patrolData.results;
  protected readonly dateFormat = PATROL_DATE_FORMAT;
  protected readonly mapRoute = `/${RoutePath.Cartes}`;

  constructor() {
    // The page may open long after the dashboard loaded the patrol.
    this.patrolData.reload();
  }

  protected progressOf(robotId: string): TrajectoryUpdate | undefined {
    return this.patrolData.progressOf(robotId);
  }

  protected checkpointCount(robotId: string): number {
    return this.patrol()?.checkpoints[robotId]?.length ?? 0;
  }

  protected stop(): void {
    this.patrolData.stop();
  }
}
