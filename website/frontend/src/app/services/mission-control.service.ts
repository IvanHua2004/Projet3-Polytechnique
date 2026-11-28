import { HttpClient } from '@angular/common/http';
import { Injectable, inject } from '@angular/core';
import { Observable } from 'rxjs';
import { ApiEndpoint } from '@app/constants/const/api.const';
import { environment } from '@environments/environment';

export interface BatteryThresholdResponse {
  threshold: number;
}

@Injectable({ providedIn: 'root' })
export class MissionControlService {
  private readonly http = inject(HttpClient);

  startMission(robotIds: string[]): Observable<unknown> {
    return this.http.post(`${environment.apiUrl}${ApiEndpoint.MissionStart}`, {
      robots: robotIds,
    });
  }

  stopMission(robotIds: string[]): Observable<unknown> {
    return this.http.post(`${environment.apiUrl}${ApiEndpoint.MissionStop}`, {
      robots: robotIds,
    });
  }

  returnMissionHome(robotIds: string[]): Observable<unknown> {
    return this.http.post(`${environment.apiUrl}${ApiEndpoint.MissionReturnHome}`, {
      robots: robotIds,
    });
  }

  identifyRobot(robotId: string): Observable<unknown> {
    return this.http.post(
      `${environment.apiUrl}${ApiEndpoint.Robots}/${encodeURIComponent(robotId)}${ApiEndpoint.RobotIdentifySuffix}`,
      {},
    );
  }

  returnRobotHome(robotId: string): Observable<unknown> {
    return this.http.post(
      `${environment.apiUrl}${ApiEndpoint.Robots}/${encodeURIComponent(robotId)}${ApiEndpoint.RobotReturnHomeSuffix}`,
      {},
    );
  }

  getBatteryThreshold(): Observable<BatteryThresholdResponse> {
    return this.http.get<BatteryThresholdResponse>(
      `${environment.apiUrl}${ApiEndpoint.BatteryThreshold}`,
    );
  }

  setBatteryThreshold(threshold: number): Observable<BatteryThresholdResponse> {
    return this.http.put<BatteryThresholdResponse>(
      `${environment.apiUrl}${ApiEndpoint.BatteryThreshold}`,
      { threshold },
    );
  }
}
