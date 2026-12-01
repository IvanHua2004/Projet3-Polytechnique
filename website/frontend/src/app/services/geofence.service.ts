import { HttpClient, HttpErrorResponse } from '@angular/common/http';
import { Injectable, computed, effect, inject, signal, untracked } from '@angular/core';
import { Observable, catchError, map, of } from 'rxjs';
import { ApiEndpoint } from '@app/constants/const/api.const';
import {
  GEOFENCE_MIN_AREA_M2,
  GEOFENCE_MIN_SIDE_M,
  GEOFENCE_SIZE_TOLERANCE_M,
  GEOFENCE_WAYPOINT_MARGIN_M,
} from '@app/constants/const/geofence.const';
import { RobotStatus } from '@app/constants/types/robot-status.type';
import { Geofence, GeofenceResult } from '@app/constants/interfaces/geofence.interface';
import { Waypoint } from '@app/constants/interfaces/trajectory.interface';
import { RobotDataService } from '@app/services/robot-data.service';
import { isInsideZone, zoneFromCorners, zoneSize } from '@app/utils/map-geometry';
import { frenchDecimal } from '@app/utils/decimal';
import { environment } from '@environments/environment';

// The fleet's safety zone in force (from the socket) and the one being drawn (R.F.19).
@Injectable({ providedIn: 'root' })
export class GeofenceService {
  private readonly http = inject(HttpClient);
  private readonly url = `${environment.apiUrl}${ApiEndpoint.Geofence}`;
  private readonly zone = signal<Geofence | null>(null);
  private readonly isDrawing = signal(false);
  private readonly draftZone = signal<Geofence | null>(null);
  // Where the drag started, while the button is down.
  private readonly anchor = signal<Waypoint | null>(null);
  private readonly busy = signal(false);
  private readonly outcome = signal<GeofenceResult | null>(null);
  private readonly robots = inject(RobotDataService).all;

  readonly current = this.zone.asReadonly();
  readonly drawing = this.isDrawing.asReadonly();
  readonly draft = this.draftZone.asReadonly();
  readonly dragging = computed(() => this.anchor() !== null);
  readonly sending = this.busy.asReadonly();
  readonly lastResult = this.outcome.asReadonly();

  readonly suspended = computed(() =>
    this.robots().some((robot) => robot.status === RobotStatus.Returning),
  );

  readonly draftSize = computed(() => {
    const draft = this.draftZone();
    return draft ? zoneSize(draft) : null;
  });

  readonly draftProblem = computed(() => {
    const size = this.draftSize();
    if (!size) {
      return null;
    }
    if (Math.min(size.width, size.height) < GEOFENCE_MIN_SIDE_M - GEOFENCE_SIZE_TOLERANCE_M) {
      return `Chaque côté doit faire au moins ${frenchDecimal(GEOFENCE_MIN_SIDE_M, 1)} m`;
    }
    if (size.area < GEOFENCE_MIN_AREA_M2 - GEOFENCE_SIZE_TOLERANCE_M) {
      return `La zone doit couvrir au moins ${GEOFENCE_MIN_AREA_M2} m²`;
    }
    return null;
  });

  readonly canApply = computed(
    () =>
      this.draftZone() !== null &&
      this.draftProblem() === null &&
      !this.busy() &&
      !this.dragging() &&
      !this.suspended(),
  );

  constructor() {
    effect(() => {
      if (this.suspended()) {
        untracked(() => this.setDrawing(false));
      }
    });
  }

  set(zone: Geofence | null): void {
    this.zone.set(zone);
  }

  setDrawing(drawing: boolean): void {
    this.isDrawing.set(drawing);
    this.outcome.set(null);
    if (!drawing) {
      this.clearDraft();
    }
  }

  allows(point: Waypoint): boolean {
    const zone = this.zone();
    return zone === null || isInsideZone(zone, point, GEOFENCE_WAYPOINT_MARGIN_M);
  }

  startDraft(point: Waypoint): void {
    this.anchor.set(point);
    this.draftZone.set(zoneFromCorners(point, point));
    this.outcome.set(null);
  }

  extendDraft(point: Waypoint): void {
    const anchor = this.anchor();
    if (anchor) {
      this.draftZone.set(zoneFromCorners(anchor, point));
    }
  }

  endDraft(point: Waypoint | null): void {
    if (point) {
      this.extendDraft(point);
    }
    this.anchor.set(null);
  }

  clearDraft(): void {
    this.anchor.set(null);
    this.draftZone.set(null);
  }

  apply(): void {
    const draft = this.draftZone();
    if (!draft || !this.canApply()) {
      return;
    }
    this.busy.set(true);
    this.request(
      this.http.put(this.url, draft),
      'Zone de sécurité appliquée à toute la flotte',
      () => {
        this.zone.set(draft);
        // Unless another rectangle was started while the robots answered.
        if (this.draftZone() === draft) {
          this.clearDraft();
        }
      },
    );
  }

  remove(): void {
    if (this.busy()) {
      return;
    }
    this.busy.set(true);
    this.request(this.http.delete(this.url), 'Zone de sécurité supprimée', () =>
      this.zone.set(null),
    );
  }

  private request(request: Observable<unknown>, success: string, onSuccess: () => void): void {
    request
      .pipe(
        map((): GeofenceResult => ({ ok: true, message: success })),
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
        if (result.ok) {
          onSuccess();
        }
      });
  }
}
