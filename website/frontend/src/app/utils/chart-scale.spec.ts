import { interpolate, niceTicks } from './chart-scale';

const TARGET = 4;
const DISTANCES = { min: 0, max: 37 };
const BATTERIES = { min: 87, max: 100 };
const FRACTIONS = { min: 0, max: 0.7 };
const FULL = 100;
const POINTS = [
  { x: 0, y: 100 },
  { x: 10, y: 90 },
  { x: 20, y: 85 },
];
const BETWEEN = { x: 5, y: 95 };
const BEYOND_X = 21;

function ticks(range: { min: number; max: number }): string {
  return niceTicks(range.min, range.max, TARGET).join(' ');
}

describe('niceTicks', () => {
  it('encloses the range with round steps', () => {
    expect(ticks(DISTANCES)).toBe('0 10 20 30 40');
    expect(ticks(BATTERIES)).toBe('85 90 95 100');
  });

  it('handles steps below one without rounding errors', () => {
    expect(ticks(FRACTIONS)).toBe('0 0.2 0.4 0.6 0.8');
  });

  it('still gives two ticks for a single value', () => {
    expect(ticks({ min: FULL, max: FULL })).toBe('100 100.5');
    expect(ticks({ min: 0, max: 0 })).toBe('0 0.5');
  });
});

describe('interpolate', () => {
  it('follows the line between two points', () => {
    expect(interpolate(POINTS, BETWEEN.x)).toBe(BETWEEN.y);
    expect(interpolate(POINTS, POINTS[1].x)).toBe(POINTS[1].y);
    expect(interpolate(POINTS, POINTS[0].x)).toBe(POINTS[0].y);
  });

  it('answers null outside the points', () => {
    expect(interpolate(POINTS, BEYOND_X)).toBeNull();
    expect(interpolate(POINTS, -1)).toBeNull();
    expect(interpolate([], 0)).toBeNull();
  });
});
