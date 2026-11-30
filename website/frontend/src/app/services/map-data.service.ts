import { Injectable, signal } from '@angular/core';
import { MapUpdate } from '@app/constants/interfaces/map-update.interface';

const RGBA_CHANNELS = 4;
const ALPHA_CHANNEL = 3;

interface ExploredMask {
  map: MapUpdate;
  alpha: Uint8ClampedArray;
}

@Injectable({ providedIn: 'root' })
export class MapDataService {
  private readonly map = signal<MapUpdate | null>(null);
  private mask: ExploredMask | null = null;

  readonly current = this.map.asReadonly();

  setMap(map: MapUpdate): void {
    this.map.set(map);
    this.decode(map);
  }

  isExplored(point: { x: number; y: number }): boolean {
    if (!this.mask) {
      return false;
    }
    const { map, alpha } = this.mask;
    const col = Math.floor((point.x - map.origin.x) / map.resolution);
    const row = map.height - 1 - Math.floor((point.y - map.origin.y) / map.resolution);
    if (col < 0 || col >= map.width || row < 0 || row >= map.height) {
      return false;
    }
    return alpha[(row * map.width + col) * RGBA_CHANNELS + ALPHA_CHANNEL] > 0;
  }

  private decode(map: MapUpdate): void {
    if (typeof Image === 'undefined' || typeof document === 'undefined') {
      return;
    }
    const image = new Image();
    image.onload = () => {
      if (this.map() !== map) {
        return;
      }
      const canvas = document.createElement('canvas');
      canvas.width = map.width;
      canvas.height = map.height;
      const context = canvas.getContext('2d');
      if (!context) {
        return;
      }
      context.drawImage(image, 0, 0);
      this.mask = { map, alpha: context.getImageData(0, 0, map.width, map.height).data };
    };
    image.src = map.image;
  }
}
