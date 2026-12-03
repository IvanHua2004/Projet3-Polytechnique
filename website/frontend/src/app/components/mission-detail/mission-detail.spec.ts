import { provideHttpClient } from '@angular/common/http';
import { rxResource } from '@angular/core/rxjs-interop';
import { ComponentFixture, TestBed } from '@angular/core/testing';
import { of } from 'rxjs';
import { ApiEndpoint } from '@app/constants/const/api.const';
import { MapUpdate } from '@app/constants/interfaces/map-update.interface';
import { MissionLog } from '@app/constants/interfaces/mission-log.interface';
import { MissionKind } from '@app/constants/types/mission-kind.type';
import { MissionStatus } from '@app/constants/types/mission-status.type';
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

describe('MissionDetail', () => {
  let fixture: ComponentFixture<MissionDetail>;

  beforeEach(() => {
    TestBed.configureTestingModule({
      providers: [provideHttpClient()],
    });
    fixture = TestBed.createComponent(MissionDetail);
  });

  function render(mapValue: MapUpdate | null, logValue: MissionLog = MISSION_LOG): void {
    const log = TestBed.runInInjectionContext(() => rxResource({ stream: () => of(logValue) }));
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
});
