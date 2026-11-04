import { DatePipe } from '@angular/common';
import { Component, inject, signal } from '@angular/core';
import { rxResource } from '@angular/core/rxjs-interop';
import { DashboardHeader } from '@app/components/dashboard-header/dashboard-header';
import { PageShell } from '@app/components/page-shell/page-shell';
import {
  BACKEND_UNREACHABLE_MESSAGE,
  EVENT_TIME_FORMAT,
  MISSION_DAY_FORMAT,
  MISSION_LIMIT_OPTIONS,
  MISSION_TIME_FORMAT,
} from '@app/constants/const/mission.const';
import { STATUS_FOR_STATE } from '@app/constants/const/robot.const';
import { MissionHistoryService } from '@app/services/mission-history.service';

@Component({
  selector: 'app-mission-history-page',
  imports: [DatePipe, DashboardHeader, PageShell],
  templateUrl: './mission-history-page.html',
  styleUrl: './mission-history-page.scss',
})
export class MissionHistoryPage {
  private readonly missionHistory = inject(MissionHistoryService);

  protected readonly limitOptions = MISSION_LIMIT_OPTIONS;
  protected readonly unreachableMessage = BACKEND_UNREACHABLE_MESSAGE;
  protected readonly dayFormat = MISSION_DAY_FORMAT;
  protected readonly timeFormat = MISSION_TIME_FORMAT;
  protected readonly eventTimeFormat = EVENT_TIME_FORMAT;
  protected readonly statusForState = STATUS_FOR_STATE;

  protected readonly limit = signal(MISSION_LIMIT_OPTIONS[0].limit);
  protected readonly openedId = signal<number | undefined>(undefined);

  protected readonly missionList = rxResource({
    params: () => ({ limit: this.limit() }),
    stream: ({ params }) => this.missionHistory.list(params.limit),
  });

  // Fetched each time a mission is opened, so a mission still running shows its latest events.
  protected readonly openedLog = rxResource({
    params: () => this.openedId(),
    stream: ({ params }) => this.missionHistory.logs(params),
  });

  protected readonly openedMap = rxResource({
    params: () => this.openedId(),
    stream: ({ params }) => this.missionHistory.map(params),
  });

  protected toggle(id: number): void {
    this.openedId.update((current) => (current === id ? undefined : id));
  }
}
