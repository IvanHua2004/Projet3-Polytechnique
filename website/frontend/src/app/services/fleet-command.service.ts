import { HttpClient } from '@angular/common/http';
import { Injectable, inject } from '@angular/core';
import { Observable } from 'rxjs';
import { ApiEndpoint } from '@app/constants/const/api.const';
import { BatteryThreshold } from '@app/constants/interfaces/battery-threshold.interface';
import { environment } from '@environments/environment';

@Injectable({ providedIn: 'root' })
export class FleetCommandService {
  private readonly http = inject(HttpClient);
  private readonly baseUrl = environment.apiUrl;

  startMission(robotIds: string[]): Observable<unknown> {
    return this.http.post(`${this.baseUrl}${ApiEndpoint.MissionStart}`, { robots: robotIds });
  }

  stopMission(robotIds: string[]): Observable<unknown> {
    return this.http.post(`${this.baseUrl}${ApiEndpoint.MissionStop}`, { robots: robotIds });
  }

  returnHome(): Observable<unknown> {
    return this.http.post(`${this.baseUrl}${ApiEndpoint.MissionReturnHome}`, {});
  }

  identify(robotId: string): Observable<unknown> {
    return this.http.post(`${this.baseUrl}${ApiEndpoint.Robots}/${robotId}/identify`, {});
  }

  getBatteryThreshold(): Observable<BatteryThreshold> {
    return this.http.get<BatteryThreshold>(`${this.baseUrl}${ApiEndpoint.BatteryThreshold}`);
  }

  setBatteryThreshold(threshold: number): Observable<BatteryThreshold> {
    return this.http.put<BatteryThreshold>(`${this.baseUrl}${ApiEndpoint.BatteryThreshold}`, {
      threshold,
    });
  }
}
