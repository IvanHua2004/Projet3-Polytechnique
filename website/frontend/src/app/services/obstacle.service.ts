import { HttpClient, HttpErrorResponse } from '@angular/common/http';
import { Injectable, inject, signal } from '@angular/core';
import { Observable, catchError, map, of } from 'rxjs';
import { ApiEndpoint } from '@app/constants/const/api.const';
import { DEFAULT_OBSTACLE_DRAFT } from '@app/constants/const/obstacle.const';
import { ActionResult } from '@app/constants/interfaces/action-result.interface';
import { Obstacle, ObstacleDraft } from '@app/constants/interfaces/obstacle.interface';
import { frenchDecimal } from '@app/utils/decimal';
import { formatHttpError } from '@app/utils/http-error';
import { environment } from '@environments/environment';

export type ObstacleResult = ActionResult;

// The list itself comes from the socket, on connect and after every change.
@Injectable({ providedIn: 'root' })
export class ObstacleService {
  private readonly http = inject(HttpClient);
  private readonly url = `${environment.apiUrl}${ApiEndpoint.Obstacles}`;
  private readonly obstacles = signal<Obstacle[]>([]);
  private readonly busy = signal(false);
  private readonly outcome = signal<ObstacleResult | null>(null);

  readonly all = this.obstacles.asReadonly();
  readonly placing = this.busy.asReadonly();
  readonly lastResult = this.outcome.asReadonly();
  readonly draft = signal<ObstacleDraft>({ ...DEFAULT_OBSTACLE_DRAFT });

  set(obstacles: Obstacle[]): void {
    this.obstacles.set(obstacles);
  }

  clearResult(): void {
    this.outcome.set(null);
  }

  place(x: number, y: number): void {
    if (this.busy()) {
      return;
    }
    this.busy.set(true);
    this.send(
      this.http.post<{ obstacle: Obstacle }>(this.url, { ...this.draft(), x, y }),
      ({ obstacle }) =>
        `${obstacle.name} ajouté en (${frenchDecimal(obstacle.x, 2)} ; ${frenchDecimal(obstacle.y, 2)})`,
    );
  }

  remove(name: string): void {
    this.send(this.http.delete(`${this.url}/${encodeURIComponent(name)}`), () => `${name} retiré`);
  }

  removeAll(): void {
    this.send(this.http.delete(this.url), () => 'Tous les obstacles ont été retirés');
  }

  private send<T>(request: Observable<T>, describe: (answer: T) => string): void {
    request
      .pipe(
        map((answer): ObstacleResult => ({ ok: true, message: describe(answer) })),
        catchError((error: HttpErrorResponse) =>
          of({
            ok: false,
            message: formatHttpError(error, 'Refusé', 'Le serveur ne répond pas'),
          }),
        ),
      )
      .subscribe((result) => {
        this.busy.set(false);
        this.outcome.set(result);
      });
  }
}
