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

describe('MissionDetail', () => {
  let fixture: ComponentFixture<MissionDetail>;

  beforeEach(() => {
    TestBed.configureTestingModule({
      providers: [provideHttpClient()],
    });
    fixture = TestBed.createComponent(MissionDetail);
  });

  function render(mapValue: MapUpdate | null): void {
    const log = TestBed.runInInjectionContext(() => rxResource({ stream: () => of(MISSION_LOG) }));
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
});
