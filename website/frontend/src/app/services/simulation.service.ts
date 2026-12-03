import { HttpClient, HttpErrorResponse } from '@angular/common/http';
import { Injectable, inject, signal } from '@angular/core';
import { catchError, map, of } from 'rxjs';
import { ApiEndpoint } from '@app/constants/const/api.const';
import { SimulationWorld } from '@app/constants/types/simulation-world.type';
import { GeofenceService } from '@app/services/geofence.service';
import { MapDataService } from '@app/services/map-data.service';
import { PatrolService } from '@app/services/patrol.service';
import { TrajectoryService } from '@app/services/trajectory.service';
import { environment } from '@environments/environment';

export interface SimulationResult {
  ok: boolean;
  message: string;
}

@Injectable({ providedIn: 'root' })
export class SimulationService {
  private readonly http = inject(HttpClient);
  private readonly mapData = inject(MapDataService);
  private readonly trajectoryData = inject(TrajectoryService);
  private readonly patrolData = inject(PatrolService);
  private readonly geofence = inject(GeofenceService);
  private readonly busy = signal(false);
  private readonly outcome = signal<SimulationResult | null>(null);

  private readonly resetCount = signal(0);

  readonly sending = this.busy.asReadonly();
  readonly lastResult = this.outcome.asReadonly();
  // Changes each time an old simulation is gone, whoever asked for it.
  readonly resets = this.resetCount.asReadonly();

  reset(world: SimulationWorld): void {
    if (this.busy()) {
      return;
    }
    this.busy.set(true);
    this.outcome.set(null);
    this.http
      .post<{ message: string }>(`${environment.apiUrl}${ApiEndpoint.SimulationReset}`, { world })
      .pipe(
        map(({ message }): SimulationResult => ({ ok: true, message })),
        catchError((error: HttpErrorResponse) => {
          const reason = (error.error as { message?: string } | null)?.message;
          return of({
            ok: false,
            message: reason ? `Refusé : ${reason}` : 'Le serveur ne répond pas',
          });
        }),
      )
      .subscribe((result) => {
        this.busy.set(false);
        this.outcome.set(result);
      });
  }

  clearResult(): void {
    this.outcome.set(null);
  }

  // What the operator placed, and what the robots mapped, is at the old map's coordinates.
  forgetWorld(): void {
    this.mapData.clear();
    this.trajectoryData.forgetAll();
    this.patrolData.forgetDrafts();
    this.geofence.setDrawing(false);
    this.resetCount.update((count) => count + 1);
  }
}
