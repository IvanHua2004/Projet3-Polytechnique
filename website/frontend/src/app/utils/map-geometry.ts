import { FULL_PERCENT } from '@app/constants/const/map.const';
import { MapUpdate } from '@app/constants/interfaces/map-update.interface';

export interface MapPoint {
  left: number;
  top: number;
}

export interface GridLines {
  columns: number[];
  rows: number[];
}

export function toMapPercent(map: MapUpdate, x: number, y: number): MapPoint {
  const widthM = map.width * map.resolution;
  const heightM = map.height * map.resolution;
  return {
    left: ((x - map.origin.x) / widthM) * FULL_PERCENT,
    top: FULL_PERCENT - ((y - map.origin.y) / heightM) * FULL_PERCENT,
  };
}

export function fromMapPercent(map: MapUpdate, point: MapPoint): { x: number; y: number } {
  return {
    x: map.origin.x + (point.left / FULL_PERCENT) * map.width * map.resolution,
    y: map.origin.y + (1 - point.top / FULL_PERCENT) * map.height * map.resolution,
  };
}

export function lengthOnMap(map: MapUpdate, lengthM: number): { width: number; height: number } {
  return {
    width: (lengthM / (map.width * map.resolution)) * FULL_PERCENT,
    height: (lengthM / (map.height * map.resolution)) * FULL_PERCENT,
  };
}

export function isInsideMap(point: MapPoint): boolean {
  return (
    point.left >= 0 && point.left <= FULL_PERCENT && point.top >= 0 && point.top <= FULL_PERCENT
  );
}

function multiplesBetween(start: number, end: number, spacing: number): number[] {
  const values: number[] = [];
  for (let index = Math.ceil(start / spacing); index * spacing <= end; index++) {
    values.push(index * spacing);
  }
  return values;
}

export function gridLines(map: MapUpdate, spacingM: number): GridLines {
  const right = map.origin.x + map.width * map.resolution;
  const top = map.origin.y + map.height * map.resolution;
  return {
    columns: multiplesBetween(map.origin.x, right, spacingM).map(
      (x) => toMapPercent(map, x, map.origin.y).left,
    ),
    rows: multiplesBetween(map.origin.y, top, spacingM).map(
      (y) => toMapPercent(map, map.origin.x, y).top,
    ),
  };
}
