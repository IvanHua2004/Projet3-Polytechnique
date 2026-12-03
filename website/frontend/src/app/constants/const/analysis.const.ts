// R.F.16: the dashboard compares at least this many completed missions.
export const MIN_ANALYSED_MISSIONS = 5;
// One colour per mission: beyond the palette, the oldest missions leave the charts.
export const MAX_ANALYSED_MISSIONS = 8;

// Categorical palette checked for colour-blind separation and contrast on --surface. The order matters:
// neighbours are the pairs that were checked.
export const SERIES_COLORS = [
  '#3987e5',
  '#d95926',
  '#199e70',
  '#c98500',
  '#d55181',
  '#008300',
  '#9085e9',
  '#e66767',
];

// Both charts are drawn in these units and scaled to the width of their card.
export const CHART_WIDTH = 640;
export const CHART_HEIGHT = 300;
export const CHART_MARGIN = { top: 24, right: 20, bottom: 44, left: 52 };
export const PLOT_WIDTH = CHART_WIDTH - CHART_MARGIN.left - CHART_MARGIN.right;
export const PLOT_HEIGHT = CHART_HEIGHT - CHART_MARGIN.top - CHART_MARGIN.bottom;

export const BAR_MAX_WIDTH = 24;
export const BAR_BAND_SHARE = 0.6;
export const BAR_CORNER_RADIUS = 4;
export const TICK_TARGET = 4;
// Past this share of the width, a tooltip opens to the left of its point.
export const TOOLTIP_FLIP_SHARE = 0.6;

export const SECONDS_PER_MINUTE = 60;
export const ANALYSIS_DATE_FORMAT = 'yyyy-MM-dd HH:mm';
export const NO_VALUE = '–';
