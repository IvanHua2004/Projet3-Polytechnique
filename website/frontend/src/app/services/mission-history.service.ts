import { HttpClient, HttpErrorResponse, HttpStatusCode } from '@angular/common/http';
import { Injectable, inject } from '@angular/core';
import { Observable, catchError, of, throwError } from 'rxjs';
import { ApiEndpoint } from '@app/constants/const/api.const';
import { MapUpdate } from '@app/constants/interfaces/map-update.interface';
import { MissionAnalysisList } from '@app/constants/interfaces/mission-analysis-list.interface';
import { MissionList } from '@app/constants/interfaces/mission-list.interface';
import { MissionLog } from '@app/constants/interfaces/mission-log.interface';
import { environment } from '@environments/environment';

@Injectable({ providedIn: 'root' })
export class MissionHistoryService {
  private readonly http = inject(HttpClient);

  list(limit: number | null): Observable<MissionList> {
    return this.http.get<MissionList>(`${environment.apiUrl}${ApiEndpoint.Missions}`, {
      params: limit === null ? {} : { limit },
    });
  }

  // The completed missions only, oldest first.
  analysis(): Observable<MissionAnalysisList> {
    return this.http.get<MissionAnalysisList>(`${environment.apiUrl}${ApiEndpoint.MissionAnalysis}`);
  }

  logs(id: number): Observable<MissionLog> {
    return this.http.get<MissionLog>(`${environment.apiUrl}${ApiEndpoint.Missions}/${id}/logs`);
  }

  // null: no map saved, because the mission is still running or ended before the robots sent one.
  map(id: number): Observable<MapUpdate | null> {
    return this.http.get<MapUpdate>(`${environment.apiUrl}${ApiEndpoint.Missions}/${id}/map`).pipe(
      catchError((error: HttpErrorResponse) =>
        error.status === HttpStatusCode.NotFound ? of(null) : throwError(() => error),
      ),
    );
  }
}
