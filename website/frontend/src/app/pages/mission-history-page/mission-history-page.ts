import { DatePipe, DecimalPipe } from '@angular/common';
import { Component, computed, effect, inject, signal, untracked } from '@angular/core';
import { rxResource } from '@angular/core/rxjs-interop';
import { DashboardHeader } from '@app/components/dashboard-header/dashboard-header';
import { MissionDetail } from '@app/components/mission-detail/mission-detail';
import { PageShell } from '@app/components/page-shell/page-shell';
import {
  BACKEND_UNREACHABLE_MESSAGE,
  DISTANCE_FORMAT,
  MISSION_DAY_FORMAT,
  MISSION_KIND_LABEL,
  MISSION_LIMIT_OPTIONS,
  MISSION_SORT_OPTIONS,
  MISSION_STATUS_LABEL,
  MISSION_TIME_FORMAT,
} from '@app/constants/const/mission.const';
import { MissionSort } from '@app/constants/types/mission-sort.type';
import { SortOrder } from '@app/constants/types/sort-order.type';
import { MissionHistoryService } from '@app/services/mission-history.service';
import { formatDuration } from '@app/utils/duration';

@Component({
  selector: 'app-mission-history-page',
  imports: [DatePipe, DecimalPipe, DashboardHeader, MissionDetail, PageShell],
  templateUrl: './mission-history-page.html',
  styleUrl: './mission-history-page.scss',
})
export class MissionHistoryPage {
  private readonly missionHistory = inject(MissionHistoryService);

  protected readonly limitOptions = MISSION_LIMIT_OPTIONS;
  protected readonly sortOptions = MISSION_SORT_OPTIONS;
  protected readonly descending = SortOrder.Descending;
  protected readonly formatDuration = formatDuration;
  protected readonly unreachableMessage = BACKEND_UNREACHABLE_MESSAGE;
  protected readonly dayFormat = MISSION_DAY_FORMAT;
  protected readonly timeFormat = MISSION_TIME_FORMAT;
  protected readonly distanceFormat = DISTANCE_FORMAT;
  protected readonly statusLabel = MISSION_STATUS_LABEL;
  protected readonly kindLabel = MISSION_KIND_LABEL;

  protected readonly limit = signal(MISSION_LIMIT_OPTIONS[0].limit);
  protected readonly sort = signal(MissionSort.Date);
  protected readonly order = signal(SortOrder.Descending);
  protected readonly page = signal(1);
  protected readonly openedId = signal<number | undefined>(undefined);

  protected readonly missionList = rxResource({
    params: () => ({ limit: this.limit(), sort: this.sort(), order: this.order(), page: this.page() }),
    stream: ({ params }) => this.missionHistory.list(params.limit, params.sort, params.order, params.page),
  });

  protected readonly totalPages = computed(() => {
    const limit = this.limit();
    const total = this.missionList.hasValue() ? this.missionList.value().total : 0;
    return limit === null || total === 0 ? 1 : Math.ceil(total / limit);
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

  constructor() {
    effect(() => {
      if (this.missionHistory.changes() === 0) {
        return;
      }
      untracked(() => {
        this.missionList.reload();
        if (this.openedId() !== undefined) {
          this.openedLog.reload();
          this.openedMap.reload();
        }
      });
    });
  }

  protected setLimit(limit: number | null): void {
    this.limit.set(limit);
    this.page.set(1);
  }

  protected sortBy(sort: MissionSort): void {
    this.page.set(1);
    if (this.sort() === sort) {
      this.order.update((order) => (order === SortOrder.Descending ? SortOrder.Ascending : SortOrder.Descending));
      return;
    }
    this.sort.set(sort);
    this.order.set(SortOrder.Descending);
  }

  protected prevPage(): void {
    this.page.update((current) => Math.max(1, current - 1));
  }

  protected nextPage(): void {
    this.page.update((current) => Math.min(this.totalPages(), current + 1));
  }

  protected toggle(id: number): void {
    this.openedId.update((current) => (current === id ? undefined : id));
  }
}
