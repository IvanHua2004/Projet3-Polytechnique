import { DatePipe, DecimalPipe } from '@angular/common';
import { HttpErrorResponse, HttpStatusCode } from '@angular/common/http';
import { Component, computed, effect, inject, signal, untracked } from '@angular/core';
import { rxResource } from '@angular/core/rxjs-interop';
import { Observable } from 'rxjs';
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
  RUNNING_MISSION_STATUSES,
} from '@app/constants/const/mission.const';
import { MissionKind } from '@app/constants/types/mission-kind.type';
import { MissionCommandResult } from '@app/constants/interfaces/mission-command-result.interface';
import { MissionStatus } from '@app/constants/types/mission-status.type';
import { MissionSort } from '@app/constants/types/mission-sort.type';
import { SortOrder } from '@app/constants/types/sort-order.type';
import { MissionHistoryService } from '@app/services/mission-history.service';
import { formatDuration } from '@app/utils/duration';

const FIRST_PAGE = 1;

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
  protected readonly page = signal(FIRST_PAGE);
  protected readonly openedId = signal<number | undefined>(undefined);
  // The mission whose deletion awaits a second click, or every finished one.
  protected readonly confirmingId = signal<number | null>(null);
  protected readonly confirmingAll = signal(false);
  protected readonly confirmingSelection = signal(false);
  private readonly checked = signal<ReadonlySet<number>>(new Set());
  protected readonly deleting = signal(false);
  protected readonly deleteResult = signal<MissionCommandResult | null>(null);

  protected readonly missionList = rxResource({
    params: () => ({
      limit: this.limit(),
      sort: this.sort(),
      order: this.order(),
      page: this.page(),
    }),
    stream: ({ params }) =>
      this.missionHistory.list(params.limit, params.sort, params.order, params.page),
  });

  protected readonly totalPages = computed(() => {
    const limit = this.limit();
    const total = this.missionList.hasValue() ? this.missionList.value().total : 0;
    return limit === null || total === 0 ? FIRST_PAGE : Math.ceil(total / limit);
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

  // Only a patrol has photos: asked for once its log says it is one.
  protected readonly openedSnapshots = rxResource({
    params: () => {
      const log = this.openedLog;
      return log.hasValue() && log.value().kind === MissionKind.Patrol ? log.value().id : undefined;
    },
    stream: ({ params }) => this.missionHistory.snapshots(params),
  });

  // Something the toolbar's button would delete.
  protected readonly hasFinished = computed(
    () =>
      this.missionList.hasValue() &&
      this.missionList.value().missions.some((mission) => !this.isRunning(mission.status)),
  );

  // The missions shown that may be deleted.
  protected readonly deletableIds = computed(() =>
    this.missionList.hasValue()
      ? this.missionList
          .value()
          .missions.filter((mission) => !this.isRunning(mission.status))
          .map((mission) => mission.id)
      : [],
  );

  // Checked and still deletable: a mission that started running or went away drops out.
  protected readonly selection = computed(() =>
    this.deletableIds().filter((id) => this.checked().has(id)),
  );

  protected readonly allSelected = computed(
    () => this.deletableIds().length > 0 && this.selection().length === this.deletableIds().length,
  );

  constructor() {
    // Only what is shown stays checked: a mission sorted out of the list, deleted elsewhere or now
    // running is dropped, and a confirmation left with nothing to delete closes.
    effect(() => {
      if (!this.missionList.hasValue()) {
        return;
      }
      const shown = new Set(this.deletableIds());
      untracked(() => {
        const kept = [...this.checked()].filter((id) => shown.has(id));
        if (kept.length !== this.checked().size) {
          this.checked.set(new Set(kept));
        }
        if (kept.length === 0) {
          this.confirmingSelection.set(false);
        }
      });
    });
    // The opened mission deleted from another dashboard: close it.
    effect(() => {
      const error = this.openedLog.error() as HttpErrorResponse | undefined;
      if (error?.status === HttpStatusCode.NotFound) {
        untracked(() => this.openedId.set(undefined));
      }
    });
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
    this.page.set(FIRST_PAGE);
  }

  protected sortBy(sort: MissionSort): void {
    this.page.set(FIRST_PAGE);
    if (this.sort() === sort) {
      this.order.update((order) =>
        order === SortOrder.Descending ? SortOrder.Ascending : SortOrder.Descending,
      );
      return;
    }
    this.sort.set(sort);
    this.order.set(SortOrder.Descending);
  }

  protected prevPage(): void {
    this.page.update((current) => Math.max(FIRST_PAGE, current - 1));
  }

  protected nextPage(): void {
    this.page.update((current) => Math.min(this.totalPages(), current + 1));
  }

  protected toggle(id: number): void {
    this.cancelDelete();
    this.openedId.update((current) => (current === id ? undefined : id));
  }

  protected isRunning(status: MissionStatus): boolean {
    return RUNNING_MISSION_STATUSES.includes(status);
  }

  protected isSelected(id: number): boolean {
    return this.checked().has(id);
  }

  protected toggleSelected(id: number): void {
    this.cancelDelete();
    this.checked.update((current) => {
      const next = new Set(current);
      if (!next.delete(id)) {
        next.add(id);
      }
      return next;
    });
  }

  protected toggleAll(): void {
    this.cancelDelete();
    this.checked.set(new Set(this.allSelected() ? [] : this.deletableIds()));
  }

  protected askDelete(id: number | null): void {
    this.cancelDelete();
    this.confirmingId.set(id);
    this.confirmingAll.set(id === null);
    this.deleteResult.set(null);
  }

  protected askDeleteSelection(): void {
    this.cancelDelete();
    this.confirmingSelection.set(true);
    this.deleteResult.set(null);
  }

  protected cancelDelete(): void {
    this.confirmingId.set(null);
    this.confirmingAll.set(false);
    this.confirmingSelection.set(false);
  }

  protected confirmDelete(): void {
    const id = this.confirmingId();
    const chosen = this.confirmingSelection() ? this.selection() : null;
    if (chosen?.length === 0) {
      this.cancelDelete();
      return;
    }
    this.deleting.set(true);
    // Closed first: its log and map are about to be gone.
    const opened = this.openedId();
    if (opened !== undefined && (opened === id || chosen?.includes(opened))) {
      this.openedId.set(undefined);
    }
    let request: Observable<{ message: string }>;
    if (chosen !== null) {
      request = this.missionHistory.removeSome(chosen);
    } else {
      request = id === null ? this.missionHistory.removeFinished() : this.missionHistory.remove(id);
    }
    // Reloaded here too, in case the socket that tells of the change is down.
    request.subscribe({
      next: (answer) => {
        if (chosen !== null) {
          this.uncheck(chosen);
        }
        this.finishDelete({ accepted: true, message: answer.message });
        this.reloadAfterDelete();
      },
      error: (error: HttpErrorResponse) => {
        if (error.status === HttpStatusCode.NotFound) {
          this.finishDelete({ accepted: true, message: 'Mission déjà supprimée' });
          this.reloadAfterDelete();
          return;
        }
        const reason = (error.error as { message?: string } | null)?.message;
        this.finishDelete({
          accepted: false,
          message: reason ? `Refusé : ${reason}` : BACKEND_UNREACHABLE_MESSAGE,
        });
      },
    });
  }

  private reloadAfterDelete(): void {
    if (this.page() > FIRST_PAGE) {
      this.page.set(FIRST_PAGE);
      return;
    }
    this.missionList.reload();
  }

  private uncheck(ids: readonly number[]): void {
    const removed = new Set(ids);
    this.checked.update((current) => new Set([...current].filter((id) => !removed.has(id))));
  }

  private finishDelete(result: MissionCommandResult): void {
    this.deleting.set(false);
    this.cancelDelete();
    this.deleteResult.set(result);
  }
}
