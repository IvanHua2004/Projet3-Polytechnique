const DECIMAL_BASE = 10;
const HALF_DECADE = 5;
const NICE_STEPS = [1, 2, HALF_DECADE, DECIMAL_BASE];

// Ticks 1, 2 or 5 times a power of ten apart, about `target` of them, that enclose [min, max].
export function niceTicks(min: number, max: number, target: number): number[] {
  const span = max > min ? max - min : 1;
  const magnitude = DECIMAL_BASE ** Math.floor(Math.log10(span / target));
  const step =
    magnitude * (NICE_STEPS.find((nice) => nice * magnitude >= span / target) ?? DECIMAL_BASE);
  const first = Math.floor(min / step);
  const last = Math.max(Math.ceil(max / step), first + 1);
  // Multiplying an integer avoids the drift of adding the step again and again.
  return Array.from({ length: last - first + 1 }, (_, index) =>
    Number(((first + index) * step).toPrecision(DECIMAL_BASE)),
  );
}

// The value at `x` on the line through the points, or null outside of them. The points are sorted by x.
export function interpolate(points: { x: number; y: number }[], x: number): number | null {
  if (points.length === 0 || x < points[0].x || x > points[points.length - 1].x) {
    return null;
  }
  const next = points.findIndex((point) => point.x >= x);
  if (next === 0) {
    return points[0].y;
  }
  const before = points[next - 1];
  const after = points[next];
  return before.y + ((x - before.x) / (after.x - before.x)) * (after.y - before.y);
}
