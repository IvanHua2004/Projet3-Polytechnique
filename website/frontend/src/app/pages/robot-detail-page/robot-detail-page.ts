import { Component, computed, inject } from '@angular/core';
import { toSignal } from '@angular/core/rxjs-interop';
import { ActivatedRoute } from '@angular/router';
import { DashboardHeader } from '../../components/dashboard-header/dashboard-header';
import { PageShell } from '../../components/page-shell/page-shell';
import { ROBOT_STATUS_LABEL, RobotDataService, RobotStatus } from '../../services/robot-data.service';

const STATUS_COLOR_VAR: Record<RobotStatus, string> = {
  online: 'var(--green)',
  mission: 'var(--blue)',
  maintenance: 'var(--amber)',
  offline: 'var(--red)',
};

@Component({
  selector: 'app-robot-detail-page',
  imports: [DashboardHeader, PageShell],
  templateUrl: './robot-detail-page.html',
  styleUrl: './robot-detail-page.scss',
})
export class RobotDetailPage {
  private readonly route = inject(ActivatedRoute);
  private readonly robotData = inject(RobotDataService);

  private readonly params = toSignal(this.route.paramMap);

  protected readonly statusLabel = ROBOT_STATUS_LABEL;

  protected readonly robot = computed(() => {
    const id = this.params()?.get('id');
    return id ? this.robotData.getById(id) : undefined;
  });

  protected statusColor(status: RobotStatus): string {
    return STATUS_COLOR_VAR[status];
  }
}
