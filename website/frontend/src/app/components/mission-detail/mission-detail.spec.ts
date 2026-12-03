import { provideHttpClient } from '@angular/common/http';
import { HttpTestingController, provideHttpClientTesting } from '@angular/common/http/testing';
import { rxResource } from '@angular/core/rxjs-interop';
import { ComponentFixture, TestBed } from '@angular/core/testing';
import { of } from 'rxjs';
import { ApiEndpoint } from '@app/constants/const/api.const';
import { DebugLog } from '@app/constants/interfaces/debug-log.interface';
import { MapUpdate } from '@app/constants/interfaces/map-update.interface';
import { MissionLog } from '@app/constants/interfaces/mission-log.interface';
import { ContractState } from '@app/constants/types/contract-state.type';
import { MissionKind } from '@app/constants/types/mission-kind.type';
import { Slope } from '@app/constants/types/slope.type';
import { MissionStatus } from '@app/constants/types/mission-status.type';
import { MissionHistoryService } from '@app/services/mission-history.service';
import { environment } from '@environments/environment';
import { MissionDetail } from './mission-detail';

const MISSIONS_URL = `${environment.apiUrl}${ApiEndpoint.Missions}`;
const MAP_RESOLUTION = 0.05;
const MAP_ORIGIN_X = -6.1;
const MAP_ORIGIN_Y = -5.1;
const MISSION_DURATION = 125;
// A 10 m by 5 m map from the origin, so its centre is at (5, 2.5).
const WIDE_MAP_WIDTH = 200;
const WIDE_MAP_HEIGHT = 100;
const WIDE_MAP_CENTRE_X = 5;
const WIDE_MAP_CENTRE_Y = 2.5;
const OFF_MAP_X = 40;
const CONFIDENCE = 0.9;
const CENTRE_PERCENT = '50%';
const BATTERY = 87.3;
const POSITION_X = 1.23;
const POSITION_Y = -0.46;
const MISSION_DISTANCE = 12.34;
const DISTANCE_TO_HOME = 4.2;
const FRESH_REPORT_SEC = 0.4;
const SILENT_REPORT_SEC = 5;
const DEBUG_LOG_URL = `${MISSIONS_URL}/2/debug-log`;

const MISSION_LOG: MissionLog = {
  id: 2,
  kind: MissionKind.Exploration,
  startedAt: '2026-10-30T18:02:11+00:00',
  events: [],
  distances: {},
  duration: MISSION_DURATION,
  robots: ['go2_1', 'go2_2'],
  status: MissionStatus.Finished,
};

const SAVED_MAP: MapUpdate = {
  image: 'data:image/png;base64,iVBORw0KGgo=',
  width: 2,
  height: 1,
  resolution: MAP_RESOLUTION,
  origin: { x: MAP_ORIGIN_X, y: MAP_ORIGIN_Y },
};

const WIDE_MAP: MapUpdate = {
  image: 'data:image/png;base64,iVBORw0KGgo=',
  width: WIDE_MAP_WIDTH,
  height: WIDE_MAP_HEIGHT,
  resolution: MAP_RESOLUTION,
  origin: { x: 0, y: 0 },
};

const FOUND_OBJECTS = [
  {
    id: 'go2_1:hazard:1',
    category: 'hazard' as const,
    x: WIDE_MAP_CENTRE_X,
    y: WIDE_MAP_CENTRE_Y,
    confidence: CONFIDENCE,
    detectedBy: 'go2_1',
  },
  {
    id: 'go2_2:hazard:2',
    category: 'hazard' as const,
    x: OFF_MAP_X,
    y: WIDE_MAP_CENTRE_Y,
    confidence: CONFIDENCE,
    detectedBy: 'go2_2',
  },
];

const SAMPLE = {
  at: '2026-10-30T18:02:12.000+00:00',
  robot: 'go2_1',
  state: ContractState.Exploring,
  battery: BATTERY,
  position: { x: POSITION_X, y: POSITION_Y, yaw: 0 },
  missionDistance: MISSION_DISTANCE,
  distanceToHome: DISTANCE_TO_HOME,
  slope: Slope.Flat,
  trajectory: null,
  reason: '',
  silentFor: FRESH_REPORT_SEC,
};

const DEBUG_LOG: DebugLog = {
  id: 2,
  periodSec: 1,
  samples: [
    SAMPLE,
    {
      ...SAMPLE,
      robot: 'go2_2',
      battery: null,
      position: null,
      trajectory: { status: 'RUNNING', patrol: true, waypoint: 2, waypointCount: 4 },
      silentFor: SILENT_REPORT_SEC,
    },
  ],
};

describe('MissionDetail', () => {
  let fixture: ComponentFixture<MissionDetail>;
  let http: HttpTestingController;

  beforeEach(() => {
    TestBed.configureTestingModule({
      providers: [provideHttpClient(), provideHttpClientTesting()],
    });
    fixture = TestBed.createComponent(MissionDetail);
    http = TestBed.inject(HttpTestingController);
  });

  afterEach(() => {
    http.verify();
  });

  function render(mapValue: MapUpdate | null, missionLog: MissionLog = MISSION_LOG): void {
    const log = TestBed.runInInjectionContext(() => rxResource({ stream: () => of(missionLog) }));
    const map = TestBed.runInInjectionContext(() => rxResource({ stream: () => of(mapValue) }));
    fixture.componentRef.setInput('log', log);
    fixture.componentRef.setInput('map', map);
    TestBed.tick();
  }

  it('should expose png, jpg, pgm and yaml export links when a saved map is displayed', async () => {
    render(SAVED_MAP);
    await fixture.whenStable();

    const element = fixture.nativeElement as HTMLElement;
    const links = [...element.querySelectorAll<HTMLAnchorElement>('.export-btn')];
    expect(links.map((link) => link.textContent?.trim())).toEqual([
      'Exporter .png',
      'Exporter .jpg',
      'Exporter .pgm',
      'Exporter .yaml',
    ]);
    expect(links.map((link) => link.getAttribute('href'))).toEqual([
      `${MISSIONS_URL}/2/map/png`,
      `${MISSIONS_URL}/2/map/jpg`,
      `${MISSIONS_URL}/2/map/pgm`,
      `${MISSIONS_URL}/2/map/yaml`,
    ]);
    expect(element.querySelector('.map-meta')?.textContent?.trim()).toContain('2 × 1 px');
  });

  it('should hide export links when the mission has no saved map', async () => {
    render(null);
    await fixture.whenStable();

    const element = fixture.nativeElement as HTMLElement;
    expect(element.querySelectorAll('.export-btn').length).toBe(0);
  });

  it('should draw the objects of interest where they were found on the final map', async () => {
    render(WIDE_MAP, { ...MISSION_LOG, semanticObjects: FOUND_OBJECTS });
    await fixture.whenStable();

    const markers = (fixture.nativeElement as HTMLElement).querySelectorAll<HTMLElement>(
      '.mission-map-frame .marker',
    );
    expect(markers.length).toBe(1);
    expect(markers[0].style.left).toBe(CENTRE_PERCENT);
    expect(markers[0].style.top).toBe(CENTRE_PERCENT);
    expect(markers[0].getAttribute('aria-label')).toBe('Extincteur');
  });

  it('should draw no object of interest when the mission has no saved map', async () => {
    render(null, { ...MISSION_LOG, semanticObjects: FOUND_OBJECTS });
    await fixture.whenStable();

    expect((fixture.nativeElement as HTMLElement).querySelector('.marker')).toBeNull();
  });

  it('should not fetch the debug log until the operator asks for it', async () => {
    render(null);
    await fixture.whenStable();

    http.expectNone(DEBUG_LOG_URL);
    const element = fixture.nativeElement as HTMLElement;
    expect(element.querySelector('.debug-table')).toBeNull();
  });

  // Opens the journal's every-second view and answers its request with the given log.
  async function openEverySecond(
    log: DebugLog,
    missionLog: MissionLog = MISSION_LOG,
  ): Promise<HTMLElement> {
    render(null, missionLog);
    await fixture.whenStable();
    const element = fixture.nativeElement as HTMLElement;
    const views = [...element.querySelectorAll<HTMLButtonElement>('.journal-view')];
    views.find((view) => view.textContent?.trim() === 'Chaque seconde')?.click();
    TestBed.tick();
    http.expectOne(DEBUG_LOG_URL).flush(log);
    await fixture.whenStable();
    return element;
  }

  function rows(element: HTMLElement): HTMLTableRowElement[] {
    return [...element.querySelectorAll<HTMLTableRowElement>('.debug-table tbody tr')];
  }

  function cells(row: HTMLTableRowElement): string[] {
    return [...row.cells].map((cell) => cell.textContent?.replace(/\s+/g, ' ').trim() ?? '');
  }

  it('should show one row a sample under the event log once its every-second view is opened (R.C.1)', async () => {
    const element = await openEverySecond(DEBUG_LOG);

    expect(element.querySelector('.event-columns')).toBeNull();
    const [first, second] = rows(element);
    expect(cells(first).slice(1)).toEqual([
      'go2_1',
      'En mission',
      '87.3 %',
      '1.23, -0.46 · 0°',
      '12.3 m',
      '4.2 m',
      'Plat',
      '',
      '',
    ]);
    expect(second.classList).toContain('is-silent');
    expect(cells(second).slice(1)).toEqual([
      'go2_2',
      'En mission',
      '—',
      '—',
      '12.3 m',
      '4.2 m',
      'Plat',
      'Patrouille RUNNING 2/4',
      'Silencieux depuis 5.0 s',
    ]);
  });

  it("should mark the report where a robot's state changes", async () => {
    const element = await openEverySecond({
      ...DEBUG_LOG,
      samples: [
        SAMPLE,
        { ...SAMPLE, state: ContractState.Returning },
        { ...SAMPLE, state: ContractState.Returning },
      ],
    });

    expect(rows(element).map((row) => row.classList.contains('is-transition'))).toEqual([
      false,
      true,
      false,
    ]);
  });

  it("should keep one robot's reports and export only them once it is chosen", async () => {
    const element = await openEverySecond(DEBUG_LOG);

    const chips = [...element.querySelectorAll<HTMLButtonElement>('.robot-chip')];
    chips.find((chip) => chip.textContent?.trim() === 'go2_2')?.click();
    await fixture.whenStable();

    expect(rows(element).length).toBe(1);
    expect(cells(rows(element)[0])[1]).toBe('En mission');
    const exportLink = element.querySelector<HTMLAnchorElement>('.debug-toolbar a.debug-btn');
    expect(exportLink?.getAttribute('href')).toBe(`${DEBUG_LOG_URL}?robot=go2_2`);
    expect(exportLink?.getAttribute('download')).toBe('mission_2_go2_2_debug.json');
  });

  it('should fetch the reports once when the operator switches back and forth', async () => {
    const element = await openEverySecond(DEBUG_LOG);
    const views = [...element.querySelectorAll<HTMLButtonElement>('.journal-view')];

    views[0].click();
    TestBed.tick();
    views[1].click();
    TestBed.tick();
    await fixture.whenStable();

    http.expectNone(DEBUG_LOG_URL);
    expect(rows(element).length).toBe(2);
  });

  it('should add each live round of its own mission once, without fetching the log again', async () => {
    const element = await openEverySecond(DEBUG_LOG, {
      ...MISSION_LOG,
      status: MissionStatus.InProgress,
    });
    const missionHistory = TestBed.inject(MissionHistoryService);
    const nextSecond = { ...SAMPLE, at: '2026-10-30T18:02:13.000+00:00' };

    missionHistory.addDebugRounds([
      { missionId: 3, samples: [nextSecond] },
      { missionId: 2, samples: [SAMPLE, nextSecond] },
    ]);
    await fixture.whenStable();

    http.expectNone(DEBUG_LOG_URL);
    expect(rows(element).map((row) => row.querySelector('time')?.getAttribute('datetime'))).toEqual(
      [SAMPLE.at, SAMPLE.at, nextSecond.at],
    );
    expect(element.querySelector('.live-badge')?.textContent?.trim()).toBe('En direct');
  });

  it('should not say live for a mission that is over', async () => {
    const element = await openEverySecond(DEBUG_LOG);

    expect(element.querySelector('.live-badge')).toBeNull();
  });

  it('should fetch the saved log again when the missions change, as after a reconnection', async () => {
    await openEverySecond(DEBUG_LOG);

    TestBed.inject(MissionHistoryService).notifyChanged();
    TestBed.tick();

    http.expectOne(DEBUG_LOG_URL).flush(DEBUG_LOG);
  });
});
