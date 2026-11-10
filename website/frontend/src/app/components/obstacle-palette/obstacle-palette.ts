import { Component, inject } from '@angular/core';
import {
  OBSTACLE_DRAG_TYPE,
  OBSTACLE_HEIGHT_RANGE,
  OBSTACLE_SHAPE_LABEL,
  OBSTACLE_SIZE_RANGE,
} from '@app/constants/const/obstacle.const';
import { ObstacleDraft, ObstacleShape } from '@app/constants/interfaces/obstacle.interface';
import { ObstacleService } from '@app/services/obstacle.service';

@Component({
  selector: 'app-obstacle-palette',
  templateUrl: './obstacle-palette.html',
  styleUrl: './obstacle-palette.scss',
})
export class ObstaclePalette {
  private readonly obstacleData = inject(ObstacleService);

  protected readonly draft = this.obstacleData.draft;
  protected readonly placing = this.obstacleData.placing;
  protected readonly result = this.obstacleData.lastResult;
  protected readonly placedObstacles = this.obstacleData.all;
  protected readonly shapes = Object.entries(OBSTACLE_SHAPE_LABEL) as [ObstacleShape, string][];
  protected readonly sizeRange = OBSTACLE_SIZE_RANGE;
  protected readonly heightRange = OBSTACLE_HEIGHT_RANGE;

  protected setShape(shape: ObstacleShape): void {
    this.draft.update((draft) => ({ ...draft, shape }));
  }

  protected setColor(event: Event): void {
    const color = (event.target as HTMLInputElement).value;
    this.draft.update((draft) => ({ ...draft, color }));
  }

  protected setForce(event: Event): void {
    const force = (event.target as HTMLInputElement).checked;
    this.draft.update((draft) => ({ ...draft, force }));
  }

  // Out of range is clamped, not a number keeps the last value.
  protected setLength(field: 'size' | 'height', event: Event): void {
    const range = field === 'size' ? OBSTACLE_SIZE_RANGE : OBSTACLE_HEIGHT_RANGE;
    const value = Number((event.target as HTMLInputElement).value);
    if (Number.isFinite(value)) {
      this.draft.update((draft: ObstacleDraft) => ({
        ...draft,
        [field]: Math.min(range.max, Math.max(range.min, value)),
      }));
    }
  }

  protected startDrag(event: DragEvent): void {
    event.dataTransfer?.setData(OBSTACLE_DRAG_TYPE, this.draft().shape);
  }

  protected remove(name: string): void {
    this.obstacleData.remove(name);
  }

  protected removeAll(): void {
    this.obstacleData.removeAll();
  }
}
