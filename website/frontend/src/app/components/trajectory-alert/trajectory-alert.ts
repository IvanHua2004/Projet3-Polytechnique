import { Component, inject } from '@angular/core';
import { Router } from '@angular/router';
import { RoutePath } from '@app/constants/const/navigation.const';
import { TrajectoryService } from '@app/services/trajectory.service';

@Component({
  selector: 'app-trajectory-alert',
  templateUrl: './trajectory-alert.html',
  styleUrl: './trajectory-alert.scss',
})
export class TrajectoryAlert {
  private readonly trajectoryData = inject(TrajectoryService);
  private readonly router = inject(Router);

  protected readonly alerts = this.trajectoryData.alerts;
  protected readonly missionInProgress = this.trajectoryData.missionInProgress;

  protected replan(robotId: string): void {
    if (this.missionInProgress()) {
      return;
    }
    this.trajectoryData.replan(robotId);
    void this.router.navigate([`/${RoutePath.Cartes}`]);
  }
}
