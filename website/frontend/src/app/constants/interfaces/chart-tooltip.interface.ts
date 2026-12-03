export interface ChartTooltip {
  // Where it points, in the chart's own units.
  x: number;
  y: number;
  title: string;
  rows: { value: string; label: string; color?: string }[];
}
