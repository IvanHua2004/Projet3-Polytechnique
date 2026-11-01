import { Injectable, signal } from '@angular/core';
import { MapUpdate } from '@app/constants/interfaces/map-update.interface';

@Injectable({ providedIn: 'root' })
export class MapDataService {
  private readonly map = signal<MapUpdate | null>(null);

  readonly current = this.map.asReadonly();

  setMap(map: MapUpdate): void {
    this.map.set(map);
  }
}
