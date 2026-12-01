import { ExploredCells, isExplored } from '@app/utils/explored-cells';

const RESOLUTION_M = 0.5;
const LEFT_M = -1;
const BOTTOM_M = -1;
const KNOWN = 255;
const HALF_CELL_M = RESOLUTION_M / 2;
// Two cells by two, as the image stores them: its top row is the map's upper row.
const CELLS: ExploredCells = {
  width: 2,
  height: 2,
  resolution: RESOLUTION_M,
  origin: { x: LEFT_M, y: BOTTOM_M },
  known: Uint8Array.from([0, KNOWN, KNOWN, KNOWN]),
};
const UPPER_ROW_Y_M = BOTTOM_M + RESOLUTION_M + HALF_CELL_M;
const LOWER_ROW_Y_M = BOTTOM_M + HALF_CELL_M;
const LEFT_COLUMN_X_M = LEFT_M + HALF_CELL_M;
const RIGHT_COLUMN_X_M = LEFT_M + RESOLUTION_M + HALF_CELL_M;
const PAST_RIGHT_EDGE_M = LEFT_M + 2 * RESOLUTION_M;

describe('explored cells', () => {
  it('should know a cell the map has seen', () => {
    expect(isExplored(CELLS, { x: RIGHT_COLUMN_X_M, y: UPPER_ROW_Y_M })).toBe(true);
    expect(isExplored(CELLS, { x: LEFT_COLUMN_X_M, y: LOWER_ROW_Y_M })).toBe(true);
  });

  it('should read the image upside down from the grid', () => {
    expect(isExplored(CELLS, { x: LEFT_COLUMN_X_M, y: UPPER_ROW_Y_M })).toBe(false);
  });

  it('should treat a point off the map as unexplored', () => {
    expect(isExplored(CELLS, { x: PAST_RIGHT_EDGE_M, y: LOWER_ROW_Y_M })).toBe(false);
    expect(isExplored(CELLS, { x: LEFT_COLUMN_X_M, y: BOTTOM_M - HALF_CELL_M })).toBe(false);
  });
});
