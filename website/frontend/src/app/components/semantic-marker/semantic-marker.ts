import { DecimalPipe } from '@angular/common';
import { Component, computed, input } from '@angular/core';
import { FULL_PERCENT } from '@app/constants/const/map.const';
import {
  SEMANTIC_POSITION_FORMAT,
  SEMANTIC_TOOLTIP_EDGE_PERCENT,
  SEMANTIC_TOOLTIP_FLIP_PERCENT,
  SemanticCategoryMeta,
} from '@app/constants/const/semantic.const';
import { SemanticObject } from '@app/constants/interfaces/semantic-object.interface';

let nextTooltipId = 0;

@Component({
  selector: 'app-semantic-marker',
  imports: [DecimalPipe],
  templateUrl: './semantic-marker.html',
  styleUrl: './semantic-marker.scss',
})
export class SemanticMarker {
  readonly object = input.required<SemanticObject>();
  readonly meta = input.required<SemanticCategoryMeta>();
  readonly left = input.required<number>();
  readonly top = input.required<number>();

  protected readonly tooltipId = `semantic-tooltip-${nextTooltipId++}`;
  protected readonly positionFormat = SEMANTIC_POSITION_FORMAT;

  protected readonly confidencePercent = computed(() =>
    Math.round(this.object().confidence * FULL_PERCENT),
  );
  protected readonly below = computed(() => this.top() < SEMANTIC_TOOLTIP_FLIP_PERCENT);
  protected readonly alignStart = computed(() => this.left() < SEMANTIC_TOOLTIP_EDGE_PERCENT);
  protected readonly alignEnd = computed(
    () => this.left() > FULL_PERCENT - SEMANTIC_TOOLTIP_EDGE_PERCENT,
  );
}
