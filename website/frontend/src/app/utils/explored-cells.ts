import { MapUpdate } from '@app/constants/interfaces/map-update.interface';
import { Waypoint } from '@app/constants/interfaces/trajectory.interface';

const RGBA_CHANNELS = 4;
const ALPHA_CHANNEL = 3;

// Which cells of a map the robots know about, free or occupied, with the geometry of that same map.
export interface ExploredCells {
  width: number;
  height: number;
  resolution: number;
  origin: { x: number; y: number };
  // One byte per pixel of the map image, row by row from its top: zero where the cell is unknown.
  known: Uint8Array;
}

export function isExplored(cells: ExploredCells, point: Waypoint): boolean {
  const column = Math.floor((point.x - cells.origin.x) / cells.resolution);
  const row = Math.floor((point.y - cells.origin.y) / cells.resolution);
  if (column < 0 || column >= cells.width || row < 0 || row >= cells.height) {
    return false;
  }
  // The image is upside down from the grid: its first row is the map's last.
  return cells.known[(cells.height - 1 - row) * cells.width + column] !== 0;
}

// The backend draws unknown cells fully transparent, so the image's alpha channel is the explored mask.
export async function readExploredCells(map: MapUpdate): Promise<ExploredCells | null> {
  try {
    const image = new Image();
    image.src = map.image;
    await image.decode();
    const canvas = document.createElement('canvas');
    canvas.width = map.width;
    canvas.height = map.height;
    const context = canvas.getContext('2d');
    if (!context) {
      return null;
    }
    context.drawImage(image, 0, 0);
    const pixels = context.getImageData(0, 0, map.width, map.height).data;
    const known = new Uint8Array(map.width * map.height);
    known.forEach((_, index) => (known[index] = pixels[index * RGBA_CHANNELS + ALPHA_CHANNEL]));
    return {
      width: map.width,
      height: map.height,
      resolution: map.resolution,
      origin: map.origin,
      known,
    };
  } catch {
    // A browser that cannot decode the image: the backend still refuses unexplored checkpoints.
    return null;
  }
}
