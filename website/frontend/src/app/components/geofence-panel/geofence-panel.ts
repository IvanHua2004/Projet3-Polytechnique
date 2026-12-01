import { frenchDecimal } from '@app/utils/decimal';
import { Component, computed, inject } from '@angular/core';
import { GEOFENCE_MIN_AREA_M2, GEOFENCE_MIN_SIDE_M } from '@app/constants/const/geofence.const';
import { GeofenceService } from '@app/services/geofence.service';
import { zoneSize } from '@app/utils/map-geometry';

@Component({
  selector: 'app-geofence-panel',
  templateUrl: './geofence-panel.html',
  styleUrl: './geofence-panel.scss',
})
export class GeofencePanel {
  private readonly geofence = inject(GeofenceService);

  protected readonly current = this.geofence.current;
  protected readonly draft = this.geofence.draft;
  protected readonly draftSize = this.geofence.draftSize;
  protected readonly problem = this.geofence.draftProblem;
  protected readonly canApply = this.geofence.canApply;
  protected readonly dragging = this.geofence.dragging;
  protected readonly sending = this.geofence.sending;
  protected readonly result = this.geofence.lastResult;
  protected readonly decimal = frenchDecimal;
  protected readonly minArea = GEOFENCE_MIN_AREA_M2;
  protected readonly minSide = GEOFENCE_MIN_SIDE_M;
  protected readonly currentArea = computed(() => {
    const zone = this.current();
    return zone ? zoneSize(zone).area : 0;
  });

  protected apply(): void {
    this.geofence.apply();
  }

  protected cancel(): void {
    this.geofence.clearDraft();
  }

  protected remove(): void {
    this.geofence.remove();
  }
}
