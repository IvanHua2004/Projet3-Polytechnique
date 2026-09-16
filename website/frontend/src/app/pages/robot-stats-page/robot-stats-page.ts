import { Component, computed, inject, signal } from '@angular/core';
import { HttpClient } from '@angular/common/http';
import { RouterLink } from '@angular/router';
import { DashboardHeader } from '../../components/dashboard-header/dashboard-header';
import { PageShell } from '../../components/page-shell/page-shell';
import { ROBOT_STATUS_LABEL, RobotDataService, RobotStat, RobotStatus } from '../../services/robot-data.service';
import { MissionDataService } from '../../services/mission-data.service';
import { environment } from '../../../environments/environment';

const SELECTABLE_STATUSES: RobotStatus[] = ['online', 'mission'];

@Component({
  selector: 'app-robot-stats-page',
  imports: [RouterLink, DashboardHeader, PageShell],
  templateUrl: './robot-stats-page.html',
  styleUrl: './robot-stats-page.scss',
})
export class RobotStatsPage {
  private readonly robotData = inject(RobotDataService);
  private readonly missionData = inject(MissionDataService);
  private readonly http = inject(HttpClient);

  protected readonly missionActive = signal(false);
  protected readonly actionStatus = signal<'idle' | 'starting' | 'moving' | 'stopping' | 'stopped' | 'error'>('idle');

  protected readonly statusLabel = ROBOT_STATUS_LABEL;
  protected readonly robots = this.robotData.getAll();

  private readonly selectedIds = signal(new Set<string>());

  protected readonly selectedCount = computed(() => this.selectedIds().size);

  protected readonly selectedNames = computed(() =>
    this.robots.filter((robot) => this.selectedIds().has(robot.id)).map((robot) => robot.name),
  );

  protected count(status: RobotStatus): number {
    return this.robots.filter((robot) => robot.status === status).length;
  }

  protected isSelectable(robot: RobotStat): boolean {
    return SELECTABLE_STATUSES.includes(robot.status);
  }

  protected isSelected(id: string): boolean {
    return this.selectedIds().has(id);
  }

  protected toggleSelect(id: string): void {
    this.selectedIds.update((current) => {
      const next = new Set(current);
      if (next.has(id)) {
        next.delete(id);
      } else {
        next.add(id);
      }
      return next;
    });
  }

  protected startMission(): void {
    if (this.selectedCount() < 2) {
      return;
    }
    this.missionData.addMission(this.selectedNames());
    this.selectedIds.set(new Set());
    this.missionActive.set(true);
    this.actionStatus.set('starting');
    this.http.post(`${environment.apiUrl}/mission/start`, {}).subscribe({
      next: () => this.actionStatus.set('moving'),
      error: () => this.actionStatus.set('error'),
    });
  }

  protected stopMission(): void {
    this.actionStatus.set('stopping');
    this.http.post(`${environment.apiUrl}/mission/stop`, {}).subscribe({
      next: () => {
        this.actionStatus.set('stopped');
        this.missionActive.set(false);
      },
      error: () => this.actionStatus.set('error'),
    });
  }
}
