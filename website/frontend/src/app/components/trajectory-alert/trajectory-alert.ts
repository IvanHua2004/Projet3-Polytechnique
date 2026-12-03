import { Component, inject } from '@angular/core';
import { RobotDataService } from '@app/services/robot-data.service';
import { Router } from '@angular/router';
import { RoutePath } from '@app/constants/const/navigation.const';
import { TrajectoryMode } from '@app/constants/interfaces/trajectory.interface';
import { TrajectoryService } from '@app/services/trajectory.service';

@Component({
  selector: 'app-trajectory-alert',
  templateUrl: './trajectory-alert.html',
  styleUrl: './trajectory-alert.scss',
})
export class TrajectoryAlert {
  private readonly trajectoryData = inject(TrajectoryService);
  private readonly router = inject(Router);
  private readonly robotData = inject(RobotDataService);

  protected readonly alerts = this.trajectoryData.alerts;
  protected readonly trajectoryMode = TrajectoryMode;

  protected inMission(robotId: string): boolean {
    return this.trajectoryData.inMission(this.robotData.getById(robotId));
  }

  protected replan(robotId: string): void {
    if (this.inMission(robotId)) {
      return;
    }
    this.trajectoryData.replan(robotId);
    void this.router.navigate([`/${RoutePath.Cartes}`]);
  }
}
