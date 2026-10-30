import { HttpClient } from '@angular/common/http';
import { Injectable, inject } from '@angular/core';
import { Observable } from 'rxjs';
import { ApiEndpoint } from '@app/constants/const/api.const';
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

  logs(id: number): Observable<MissionLog> {
    return this.http.get<MissionLog>(`${environment.apiUrl}${ApiEndpoint.Missions}/${id}/logs`);
  }
}
