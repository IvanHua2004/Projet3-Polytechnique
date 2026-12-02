import { DatePipe } from '@angular/common';
import { Component, computed, inject, signal } from '@angular/core';
import { rxResource } from '@angular/core/rxjs-interop';
import { DashboardHeader } from '@app/components/dashboard-header/dashboard-header';
import { PageShell } from '@app/components/page-shell/page-shell';
import {
  ANALYSIS_DATE_FORMAT,
  BAR_BAND_SHARE,
  BAR_CORNER_RADIUS,
  BAR_MAX_WIDTH,
  CHART_HEIGHT,
  CHART_MARGIN,
  CHART_WIDTH,
  MAX_ANALYSED_MISSIONS,
  MIN_ANALYSED_MISSIONS,
  NO_VALUE,
  PLOT_HEIGHT,
  PLOT_WIDTH,
  SECONDS_PER_MINUTE,
  SERIES_COLORS,
  TICK_TARGET,
  TOOLTIP_FLIP_SHARE,
} from '@app/constants/const/analysis.const';
import { FULL_PERCENT } from '@app/constants/const/map.const';
import { BACKEND_UNREACHABLE_MESSAGE } from '@app/constants/const/mission.const';
import { ChartTooltip } from '@app/constants/interfaces/chart-tooltip.interface';
import { MissionAnalysis } from '@app/constants/interfaces/mission-analysis.interface';
import { MissionHistoryService } from '@app/services/mission-history.service';
import { interpolate, niceTicks } from '@app/utils/chart-scale';

const NUMBER_FORMAT = new Intl.NumberFormat('fr-CA', {
  minimumFractionDigits: 1,
  maximumFractionDigits: 1,
});
const PLOT_BOTTOM = CHART_MARGIN.top + PLOT_HEIGHT;

@Component({
  selector: 'app-analysis-page',
  imports: [DatePipe, DashboardHeader, PageShell],
  templateUrl: './analysis-page.html',
  styleUrl: './analysis-page.scss',
})
export class AnalysisPage {
  private readonly missionHistory = inject(MissionHistoryService);

  protected readonly unreachableMessage = BACKEND_UNREACHABLE_MESSAGE;
  protected readonly minMissions = MIN_ANALYSED_MISSIONS;
  protected readonly dateFormat = ANALYSIS_DATE_FORMAT;
  protected readonly viewBox = `0 0 ${CHART_WIDTH} ${CHART_HEIGHT}`;
  protected readonly plot = {
    left: CHART_MARGIN.left,
    right: CHART_MARGIN.left + PLOT_WIDTH,
    top: CHART_MARGIN.top,
    bottom: PLOT_BOTTOM,
    width: PLOT_WIDTH,
    height: PLOT_HEIGHT,
    centerX: CHART_MARGIN.left + PLOT_WIDTH / 2,
    chartHeight: CHART_HEIGHT,
  };

  protected readonly analysis = rxResource({ stream: () => this.missionHistory.analysis() });

  protected readonly rateTooltip = signal<ChartTooltip | undefined>(undefined);
  protected readonly batteryTooltip = signal<ChartTooltip | undefined>(undefined);

  // The most recent completed missions, oldest first: every figure of the page describes these.
  protected readonly missions = computed(() =>
    this.analysis.hasValue() ? this.analysis.value().missions.slice(-MAX_ANALYSED_MISSIONS) : [],
  );

  protected readonly tiles = computed(() => {
    const missions = this.missions();
    return [
      { label: 'Missions terminées', value: String(missions.length) },
      {
        label: 'Durée moyenne',
        value: this.duration(mean(missions.map((mission) => mission.durationSec))),
      },
      {
        label: 'Surface explorée moyenne',
        value: this.amount(mean(missions.map((mission) => mission.exploredAreaM2)), 'm²'),
      },
      {
        label: 'Distance moyenne par mission',
        value: this.amount(mean(missions.map((mission) => mission.distanceM)), 'm'),
      },
    ];
  });

  // Analysis 1: the area mapped per minute of mission, one column per mission.
  protected readonly rateChart = computed(() => {
    const rated = this.missions().flatMap((mission) => {
      const rate = this.explorationRate(mission);
      return rate === null ? [] : [{ mission, rate }];
    });
    const ticks = niceTicks(0, Math.max(0, ...rated.map((row) => row.rate)), TICK_TARGET);
    const top = ticks[ticks.length - 1];
    const band = PLOT_WIDTH / Math.max(rated.length, 1);
    const width = Math.min(BAR_MAX_WIDTH, band * BAR_BAND_SHARE);
    const bars = rated.map(({ mission, rate }, index) => {
      const centerX = CHART_MARGIN.left + band * (index + 1 / 2);
      const y = PLOT_BOTTOM - (rate / top) * PLOT_HEIGHT;
      return {
        mission,
        rate,
        centerX,
        y,
        bandX: centerX - band / 2,
        band,
        path: columnPath(centerX - width / 2, y, width),
        label: `Mission ${mission.id} : ${this.amount(rate, 'm²/min')}`,
      };
    });
    return {
      bars,
      ticks: ticks.map((value) => ({ value, y: PLOT_BOTTOM - (value / top) * PLOT_HEIGHT })),
    };
  });

  // Analysis 2: the battery left against the distance covered, one line per mission.
  protected readonly batteryChart = computed(() => {
    const tracked = this.missions().filter((mission) => mission.batteryCurve.length > 1);
    const points = tracked.flatMap((mission) => mission.batteryCurve);
    const xTicks = niceTicks(0, Math.max(0, ...points.map((point) => point.distance)), TICK_TARGET);
    const yTicks = niceTicks(
      Math.min(FULL_PERCENT, ...points.map((point) => point.battery)),
      Math.max(0, ...points.map((point) => point.battery)),
      TICK_TARGET,
    );
    const xTop = xTicks[xTicks.length - 1];
    const [yBottom, yTop] = [yTicks[0], yTicks[yTicks.length - 1]];
    const toX = (distance: number): number => CHART_MARGIN.left + (distance / xTop) * PLOT_WIDTH;
    const toY = (battery: number): number =>
      PLOT_BOTTOM - ((battery - yBottom) / (yTop - yBottom)) * PLOT_HEIGHT;
    const series = tracked.map((mission) => {
      const last = mission.batteryCurve[mission.batteryCurve.length - 1];
      return {
        mission,
        color: this.color(mission),
        curve: mission.batteryCurve.map((point) => ({ x: point.distance, y: point.battery })),
        line: mission.batteryCurve
          .map((point) => `${toX(point.distance)},${toY(point.battery)}`)
          .join(' '),
        endX: toX(last.distance),
        endY: toY(last.battery),
      };
    });
    return {
      series,
      xTop,
      toY,
      xTicks: xTicks.map((value) => ({ value, x: toX(value) })),
      yTicks: yTicks.map((value) => ({ value, y: toY(value) })),
    };
  });

  // The colour follows the mission id, not its place in the chart, so a new mission rarely repaints the others. The
  // missions shown do not have consecutive ids (interrupted ones are skipped), so when two ids share a colour the later
  // one takes the next free colour; there are as many colours as missions shown, so one is always free.
  private readonly colors = computed(() => {
    const used = new Set<string>();
    const colors = new Map<number, string>();
    for (const mission of [...this.missions()].sort((first, second) => first.id - second.id)) {
      let index = (mission.id - 1) % SERIES_COLORS.length;
      while (used.has(SERIES_COLORS[index]) && used.size < SERIES_COLORS.length) {
        index = (index + 1) % SERIES_COLORS.length;
      }
      used.add(SERIES_COLORS[index]);
      colors.set(mission.id, SERIES_COLORS[index]);
    }
    return colors;
  });

  protected color(mission: MissionAnalysis): string {
    return this.colors().get(mission.id) ?? SERIES_COLORS[(mission.id - 1) % SERIES_COLORS.length];
  }

  protected explorationRate(mission: MissionAnalysis): number | null {
    if (mission.exploredAreaM2 === null || mission.durationSec <= 0) {
      return null;
    }
    return mission.exploredAreaM2 / (mission.durationSec / SECONDS_PER_MINUTE);
  }

  // How far the robots went on one percent of battery.
  protected range(mission: MissionAnalysis): number | null {
    return mission.distanceM === null || !mission.batteryUsed
      ? null
      : mission.distanceM / mission.batteryUsed;
  }

  protected amount(value: number | null, unit: string): string {
    return value === null ? NO_VALUE : `${NUMBER_FORMAT.format(value)} ${unit}`;
  }

  protected duration(seconds: number | null): string {
    if (seconds === null) {
      return NO_VALUE;
    }
    const rounded = Math.round(seconds);
    return `${Math.floor(rounded / SECONDS_PER_MINUTE)} min ${String(rounded % SECONDS_PER_MINUTE).padStart(2, '0')} s`;
  }

  protected showRate(bar: {
    mission: MissionAnalysis;
    rate: number;
    centerX: number;
    y: number;
  }): void {
    this.rateTooltip.set({
      x: bar.centerX,
      y: bar.y,
      title: `Mission ${bar.mission.id}`,
      rows: [
        { value: this.amount(bar.rate, 'm²/min'), label: 'vitesse' },
        { value: this.amount(bar.mission.exploredAreaM2, 'm²'), label: 'explorés' },
        { value: this.duration(bar.mission.durationSec), label: 'de mission' },
      ],
    });
  }

  // The pointer only has to pick a distance: the tooltip then reads every mission at that distance.
  protected showBattery(event: PointerEvent): void {
    const chart = this.batteryChart();
    const frame = (event.currentTarget as SVGElement).getBoundingClientRect();
    const x = Math.min(
      Math.max(((event.clientX - frame.left) / frame.width) * CHART_WIDTH, this.plot.left),
      this.plot.right,
    );
    const distance = ((x - this.plot.left) / PLOT_WIDTH) * chart.xTop;
    const rows = chart.series.flatMap((series) => {
      const battery = interpolate(series.curve, distance);
      return battery === null
        ? []
        : [
            {
              battery,
              value: this.amount(battery, '%'),
              label: `mission ${series.mission.id}`,
              color: series.color,
            },
          ];
    });
    this.batteryTooltip.set({
      x,
      y: Math.min(...rows.map((row) => chart.toY(row.battery)), PLOT_BOTTOM),
      title: `À ${this.amount(distance, 'm')}`,
      rows,
    });
  }

  protected tooltipStyle(tooltip: ChartTooltip): Record<string, string> {
    return {
      left: `${(tooltip.x / CHART_WIDTH) * FULL_PERCENT}%`,
      top: `${(tooltip.y / CHART_HEIGHT) * FULL_PERCENT}%`,
    };
  }

  protected flipped(tooltip: ChartTooltip): boolean {
    return tooltip.x / CHART_WIDTH > TOOLTIP_FLIP_SHARE;
  }
}

function mean(values: (number | null)[]): number | null {
  const known = values.filter((value) => value !== null);
  return known.length === 0 ? null : known.reduce((sum, value) => sum + value, 0) / known.length;
}

// A column rounded at its data end, square on the baseline.
function columnPath(x: number, y: number, width: number): string {
  const radius = Math.min(BAR_CORNER_RADIUS, PLOT_BOTTOM - y, width / 2);
  return (
    `M${x},${PLOT_BOTTOM} V${y + radius} Q${x},${y} ${x + radius},${y} ` +
    `H${x + width - radius} Q${x + width},${y} ${x + width},${y + radius} V${PLOT_BOTTOM} Z`
  );
}
