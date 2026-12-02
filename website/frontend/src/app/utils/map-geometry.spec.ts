import { FULL_PERCENT } from '@app/constants/const/map.const';
import { MapUpdate } from '@app/constants/interfaces/map-update.interface';
import { Geofence } from '@app/constants/interfaces/geofence.interface';
import {
  clampRectToMap,
  clampToMap,
  fromMapPercent,
  gridLines,
  isInsideMap,
  isInsideZone,
  lengthOnMap,
  toMapPercent,
  zoneFromCorners,
  zoneOnMap,
  zoneSize,
} from '@app/utils/map-geometry';

const LEFT_M = -5;
const BOTTOM_M = -2;
const WIDTH_M = 10;
const HEIGHT_M = 5;
const RESOLUTION_M = 0.05;
const HALF = 2;
const MAP: MapUpdate = {
  image: '',
  width: WIDTH_M / RESOLUTION_M,
  height: HEIGHT_M / RESOLUTION_M,
  resolution: RESOLUTION_M,
  origin: { x: LEFT_M, y: BOTTOM_M },
};
const WIDE_SPACING_M = 2;
const CLICK_X_M = 1.25;
const CLICK_Y_M = -0.5;
const OBSTACLE_M = 0.5;
const PRECISION = 9;
const LINES_EVERY_WIDE_SPACING = 5;
// x from -1 to 3, y from -2 to 1: the bottom left of the map is (-5, -2).
const ZONE: Geofence = { min: { x: -1, y: -2 }, max: { x: 3, y: 1 } };
const ZONE_WIDTH_M = 4;
const ZONE_HEIGHT_M = 3;

describe('map geometry', () => {
  it('should place the map origin at the bottom left corner', () => {
    expect(toMapPercent(MAP, LEFT_M, BOTTOM_M)).toEqual({ left: 0, top: FULL_PERCENT });
  });

  it('should place the far corner of the map at the top right corner', () => {
    expect(toMapPercent(MAP, LEFT_M + WIDTH_M, BOTTOM_M + HEIGHT_M)).toEqual({
      left: FULL_PERCENT,
      top: 0,
    });
  });

  it('should place a point in the middle of the map at the middle', () => {
    const middle = toMapPercent(MAP, LEFT_M + WIDTH_M / HALF, BOTTOM_M + HEIGHT_M / HALF);

    expect(middle).toEqual({ left: FULL_PERCENT / HALF, top: FULL_PERCENT / HALF });
  });

  it('should tell whether a point is on the map', () => {
    expect(isInsideMap({ left: FULL_PERCENT / HALF, top: FULL_PERCENT / HALF })).toBe(true);
    expect(isInsideMap({ left: -1, top: FULL_PERCENT / HALF })).toBe(false);
    expect(isInsideMap({ left: FULL_PERCENT / HALF, top: FULL_PERCENT + 1 })).toBe(false);
  });

  it('should turn a point on the map back into the world point it shows', () => {
    const world = fromMapPercent(MAP, toMapPercent(MAP, CLICK_X_M, CLICK_Y_M));

    expect(world.x).toBeCloseTo(CLICK_X_M, PRECISION);
    expect(world.y).toBeCloseTo(CLICK_Y_M, PRECISION);
  });

  it('should put the top left corner of the map at its far left, top edge', () => {
    expect(fromMapPercent(MAP, { left: 0, top: 0 })).toEqual({ x: LEFT_M, y: BOTTOM_M + HEIGHT_M });
  });

  it('should size an obstacle in percent of the map width and height', () => {
    expect(lengthOnMap(MAP, OBSTACLE_M)).toEqual({
      width: (OBSTACLE_M / WIDTH_M) * FULL_PERCENT,
      height: (OBSTACLE_M / HEIGHT_M) * FULL_PERCENT,
    });
  });

  it('should draw a grid line at every whole metre, edges included', () => {
    const lines = gridLines(MAP, 1);

    expect(lines.columns.length).toBe(WIDTH_M + 1);
    expect(lines.columns[0]).toBe(0);
    expect(lines.columns[WIDTH_M]).toBe(FULL_PERCENT);
    expect(lines.rows.length).toBe(HEIGHT_M + 1);
  });

  it('should draw fewer lines with a wider spacing', () => {
    expect(gridLines(MAP, WIDE_SPACING_M).columns.length).toBe(LINES_EVERY_WIDE_SPACING);
  });

  it('should make the same rectangle from its corners in any order', () => {
    expect(zoneFromCorners(ZONE.max, ZONE.min)).toEqual(ZONE);
    expect(zoneFromCorners({ x: -1, y: 1 }, { x: 3, y: -2 })).toEqual(ZONE);
  });

  it('should measure a rectangle', () => {
    expect(zoneSize(ZONE)).toEqual({
      width: ZONE_WIDTH_M,
      height: ZONE_HEIGHT_M,
      area: ZONE_WIDTH_M * ZONE_HEIGHT_M,
    });
  });

  it('should tell the points inside a rectangle, its edges included', () => {
    expect(isInsideZone(ZONE, { x: 0, y: 0 })).toBe(true);
    expect(isInsideZone(ZONE, ZONE.min)).toBe(true);
    expect(isInsideZone(ZONE, { x: CLICK_X_M, y: BOTTOM_M - 1 })).toBe(false);
  });

  it('should place a rectangle on the map from its top left corner', () => {
    const rect = zoneOnMap(MAP, ZONE);

    expect(rect.left).toBeCloseTo(((ZONE.min.x - LEFT_M) / WIDTH_M) * FULL_PERCENT, PRECISION);
    expect(rect.top).toBeCloseTo(
      FULL_PERCENT - ((ZONE.max.y - BOTTOM_M) / HEIGHT_M) * FULL_PERCENT,
      PRECISION,
    );
    expect(rect.width).toBeCloseTo((ZONE_WIDTH_M / WIDTH_M) * FULL_PERCENT, PRECISION);
    expect(rect.height).toBeCloseTo((ZONE_HEIGHT_M / HEIGHT_M) * FULL_PERCENT, PRECISION);
  });

  it('should bring a point off the map back to its nearest edge', () => {
    expect(clampToMap({ left: -1, top: FULL_PERCENT + 1 })).toEqual({ left: 0, top: FULL_PERCENT });
    expect(clampToMap({ left: FULL_PERCENT / HALF, top: 1 })).toEqual({
      left: FULL_PERCENT / HALF,
      top: 1,
    });
  });

  it('should keep only the part of a rectangle that is on the map', () => {
    expect(
      clampRectToMap({
        left: -1,
        top: FULL_PERCENT / HALF,
        width: FULL_PERCENT,
        height: FULL_PERCENT,
      }),
    ).toEqual({
      left: 0,
      top: FULL_PERCENT / HALF,
      width: FULL_PERCENT - 1,
      height: FULL_PERCENT / HALF,
    });
  });
});
