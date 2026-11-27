import { Injectable, signal } from '@angular/core';
import { MapUpdate } from '@app/constants/interfaces/map-update.interface';
import { Waypoint } from '@app/constants/interfaces/trajectory.interface';
import { ExploredCells, isExplored, readExploredCells } from '@app/utils/explored-cells';

@Injectable({ providedIn: 'root' })
export class MapDataService {
  private readonly map = signal<MapUpdate | null>(null);
  private readonly explored = signal<ExploredCells | null>(null);

  readonly current = this.map.asReadonly();

  setMap(map: MapUpdate): void {
    this.map.set(map);
    void readExploredCells(map).then((cells) => {
      // Maps arrive every few seconds: an older one decoded late must not replace a newer one.
      if (this.map() === map) {
        this.explored.set(cells);
      }
    });
  }

  // Until the map is decoded nothing is refused here, since the backend checks again before a patrol (R.F.29).
  isExplored(point: Waypoint): boolean {
    const cells = this.explored();
    return cells === null || isExplored(cells, point);
  }
}
