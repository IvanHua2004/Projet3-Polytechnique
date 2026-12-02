import { HttpClient, HttpErrorResponse, HttpStatusCode } from '@angular/common/http';
import { Injectable, inject, signal } from '@angular/core';
import { Observable, catchError, map, of, throwError } from 'rxjs';
import { ApiEndpoint } from '@app/constants/const/api.const';
import { MapUpdate } from '@app/constants/interfaces/map-update.interface';
import { SNAPSHOTS_PATH } from '@app/constants/const/patrol.const';
import { PatrolSnapshot } from '@app/constants/interfaces/patrol.interface';
import { MissionAnalysisList } from '@app/constants/interfaces/mission-analysis-list.interface';
import { MissionList } from '@app/constants/interfaces/mission-list.interface';
import { MissionLog } from '@app/constants/interfaces/mission-log.interface';
import { MissionsDeletion } from '@app/constants/interfaces/missions-deletion.interface';
import { MissionSort } from '@app/constants/types/mission-sort.type';
import { SortOrder } from '@app/constants/types/sort-order.type';
import { environment } from '@environments/environment';

@Injectable({ providedIn: 'root' })
export class MissionHistoryService {
  private readonly http = inject(HttpClient);
  private readonly changeCount = signal(0);

  readonly changes = this.changeCount.asReadonly();

  notifyChanged(): void {
    this.changeCount.update((count) => count + 1);
  }

  list(
    limit: number | null,
    sort: MissionSort,
    order: SortOrder,
    page = 1,
  ): Observable<MissionList> {
    return this.http.get<MissionList>(`${environment.apiUrl}${ApiEndpoint.Missions}`, {
      params: {
        ...(limit === null ? {} : { limit }),
        sort,
        order,
        ...(limit !== null && page > 1 ? { page } : {}),
      },
    });
  }

  mapPgmUrl(id: number): string {
    return `${environment.apiUrl}${ApiEndpoint.Missions}/${id}/map/pgm`;
  }

  mapYamlUrl(id: number): string {
    return `${environment.apiUrl}${ApiEndpoint.Missions}/${id}/map/yaml`;
  }

  mapPngUrl(id: number): string {
    return `${environment.apiUrl}${ApiEndpoint.Missions}/${id}/map/png`;
  }

  mapJpgUrl(id: number): string {
    return `${environment.apiUrl}${ApiEndpoint.Missions}/${id}/map/jpg`;
  }

  remove(id: number): Observable<{ id: number; message: string }> {
    return this.http.delete<{ id: number; message: string }>(
      `${environment.apiUrl}${ApiEndpoint.Missions}/${id}`,
    );
  }

  // Every mission that is over; the running ones stay.
  removeFinished(): Observable<MissionsDeletion> {
    return this.http.delete<MissionsDeletion>(`${environment.apiUrl}${ApiEndpoint.Missions}`);
  }

  // Those of ids that are over; the running and unknown ones are skipped.
  removeSome(ids: readonly number[]): Observable<MissionsDeletion> {
    return this.http.delete<MissionsDeletion>(`${environment.apiUrl}${ApiEndpoint.Missions}`, {
      params: { ids: ids.join(',') },
    });
  }

  // The completed missions only, oldest first.
  analysis(): Observable<MissionAnalysisList> {
    return this.http.get<MissionAnalysisList>(
      `${environment.apiUrl}${ApiEndpoint.MissionAnalysis}`,
    );
  }

  logs(id: number): Observable<MissionLog> {
    return this.http.get<MissionLog>(`${environment.apiUrl}${ApiEndpoint.Missions}/${id}/logs`);
  }

  // The photos a patrol's robots took at their checkpoints (R.F.29).
  snapshots(id: number): Observable<PatrolSnapshot[]> {
    return this.http
      .get<{ snapshots: PatrolSnapshot[] }>(
        `${environment.apiUrl}${ApiEndpoint.Missions}/${id}/${SNAPSHOTS_PATH}`,
      )
      .pipe(map(({ snapshots }) => snapshots));
  }

  // null: no map saved, because the mission is still running or ended before the robots sent one.
  map(id: number): Observable<MapUpdate | null> {
    return this.http
      .get<MapUpdate>(`${environment.apiUrl}${ApiEndpoint.Missions}/${id}/map`)
      .pipe(
        catchError((error: HttpErrorResponse) =>
          error.status === HttpStatusCode.NotFound ? of(null) : throwError(() => error),
        ),
      );
  }
}
