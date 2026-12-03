import { HttpClient } from '@angular/common/http';
import { Injectable, inject, signal } from '@angular/core';
import { ApiEndpoint } from '@app/constants/const/api.const';
import { ALERT_CATCH_UP_LIMIT, ALERT_CATCH_UP_MS } from '@app/constants/const/safety-alert.const';
import { SafetyAlertList } from '@app/constants/interfaces/safety-alert-list.interface';
import { SafetyAlert } from '@app/constants/interfaces/safety-alert.interface';
import { environment } from '@environments/environment';

// The stops the robots made on their own, shown until the operator dismisses them.
@Injectable({ providedIn: 'root' })
export class SafetyAlertService {
  private readonly http = inject(HttpClient);
  private readonly shown = signal<SafetyAlert[]>([]);
  private readonly seenIds = new Set<number>();

  // The most recent first.
  readonly active = this.shown.asReadonly();

  constructor() {
    this.catchUp();
  }

  raise(alert: SafetyAlert): void {
    if (this.seenIds.has(alert.id)) {
      return;
    }
    this.seenIds.add(alert.id);
    this.shown.update((current) => [alert, ...current].sort((a, b) => b.id - a.id));
  }

  dismiss(id: number): void {
    this.shown.update((current) => current.filter((alert) => alert.id !== id));
  }

  // The live feed only carries what is raised while it is connected.
  catchUp(): void {
    this.http
      .get<SafetyAlertList>(`${environment.apiUrl}${ApiEndpoint.Alerts}`, {
        params: { limit: ALERT_CATCH_UP_LIMIT },
      })
      .subscribe({
        next: ({ alerts }) => {
          const oldest = Date.now() - ALERT_CATCH_UP_MS;
          alerts
            .filter((alert) => Date.parse(alert.at) >= oldest)
            .forEach((alert) => this.raise(alert));
        },
        // The header already says when the backend does not answer.
        error: () => undefined,
      });
  }
}
