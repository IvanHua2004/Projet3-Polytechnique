import { FULL_PERCENT } from '@app/constants/const/map.const';
import { Geofence, GeofenceSize } from '@app/constants/interfaces/geofence.interface';
import { MapUpdate } from '@app/constants/interfaces/map-update.interface';
import { Waypoint } from '@app/constants/interfaces/trajectory.interface';

export interface MapPoint {
  left: number;
  top: number;
}

// A rectangle on the map, in percent of its width and height.
export interface MapRect {
  left: number;
  top: number;
  width: number;
  height: number;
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

export function clampToMap(point: MapPoint): MapPoint {
  return {
    left: Math.min(Math.max(point.left, 0), FULL_PERCENT),
    top: Math.min(Math.max(point.top, 0), FULL_PERCENT),
  };
}

export function zoneFromCorners(first: Waypoint, second: Waypoint): Geofence {
  return {
    min: { x: Math.min(first.x, second.x), y: Math.min(first.y, second.y) },
    max: { x: Math.max(first.x, second.x), y: Math.max(first.y, second.y) },
  };
}

export function zoneSize(zone: Geofence): GeofenceSize {
  const width = zone.max.x - zone.min.x;
  const height = zone.max.y - zone.min.y;
  return { width, height, area: width * height };
}

export function isInsideZone(zone: Geofence, point: Waypoint, margin = 0): boolean {
  return (
    point.x >= zone.min.x + margin &&
    point.x <= zone.max.x - margin &&
    point.y >= zone.min.y + margin &&
    point.y <= zone.max.y - margin
  );
}

// The part of rect on the map: nothing is drawn outside the frame.
export function clampRectToMap(rect: MapRect): MapRect {
  const topLeft = clampToMap(rect);
  const bottomRight = clampToMap({ left: rect.left + rect.width, top: rect.top + rect.height });
  return {
    ...topLeft,
    width: bottomRight.left - topLeft.left,
    height: bottomRight.top - topLeft.top,
  };
}

export function zoneOnMap(map: MapUpdate, zone: Geofence): MapRect {
  const topLeft = toMapPercent(map, zone.min.x, zone.max.y);
  const bottomRight = toMapPercent(map, zone.max.x, zone.min.y);
  return {
    left: topLeft.left,
    top: topLeft.top,
    width: bottomRight.left - topLeft.left,
    height: bottomRight.top - topLeft.top,
  };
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
