import { provideHttpClient } from '@angular/common/http';
import { HttpTestingController, provideHttpClientTesting } from '@angular/common/http/testing';
import { Component } from '@angular/core';
import { ComponentFixture, TestBed } from '@angular/core/testing';
import { provideRouter } from '@angular/router';
import { DashboardHeader } from '@app/components/dashboard-header/dashboard-header';
import { ApiEndpoint } from '@app/constants/const/api.const';
import { BACKEND_UNREACHABLE_MESSAGE } from '@app/constants/const/mission.const';
import { MissionAnalysis } from '@app/constants/interfaces/mission-analysis.interface';
import { environment } from '@environments/environment';
import { AnalysisPage } from './analysis-page';

const MIN_MISSIONS = 5;
const MAX_MISSIONS = 8;
const TRACKED_COLUMNS = 3;
const ANALYSIS_URL = `${environment.apiUrl}${ApiEndpoint.MissionAnalysis}`;

function missions(count: number): MissionAnalysis[] {
  return Array.from({ length: count }, (_, index) => mission(index + 1));
}

// 20 m² explored in 10 minutes: 2 m²/min. No telemetry, as a mission recorded before it was.
function mission(id: number, fields: Partial<MissionAnalysis> = {}): MissionAnalysis {
  return {
    id,
    startedAt: '2026-11-04T15:11:54+00:00',
    durationSec: 600,
    robots: ['go2_1', 'go2_2'],
    exploredAreaM2: 20,
    distanceM: null,
    batteryUsed: null,
    batteryCurve: [],
    ...fields,
  };
}

const TRACKED = {
  distanceM: 40,
  batteryUsed: 8,
  batteryCurve: [
    { distance: 0, battery: 100 },
    { distance: 40, battery: 92 },
  ],
};

// The real header fetches the robots and opens the live socket: neither is this page's to test.
@Component({ selector: 'app-dashboard-header', template: '' })
class DashboardHeaderStub {}

describe('AnalysisPage', () => {
  let fixture: ComponentFixture<AnalysisPage>;
  let http: HttpTestingController;

  beforeEach(() => {
    TestBed.configureTestingModule({
      providers: [provideHttpClient(), provideHttpClientTesting(), provideRouter([])],
    });
    TestBed.overrideComponent(AnalysisPage, {
      remove: { imports: [DashboardHeader] },
      add: { imports: [DashboardHeaderStub] },
    });
    http = TestBed.inject(HttpTestingController);
    fixture = TestBed.createComponent(AnalysisPage);
    TestBed.tick();
  });

  afterEach(() => http.verify());

  function page(): HTMLElement {
    return fixture.nativeElement as HTMLElement;
  }

  function texts(selector: string): string[] {
    return [...page().querySelectorAll(selector)].map((element) => spaced(element.textContent));
  }

  // Collapses the non-breaking spaces between a value and its unit too.
  function spaced(text: string | null): string {
    return text?.trim().replace(/\s+/g, ' ') ?? '';
  }

  async function answer(analysed: MissionAnalysis[]): Promise<void> {
    http.expectOne(ANALYSIS_URL).flush({ missions: analysed });
    await fixture.whenStable();
  }

  it('should say how many completed missions are missing under five', async () => {
    await answer([mission(1), mission(2)]);

    expect(texts('.notice')[0]).toContain('au moins 5 missions terminées : 2 enregistrées');
  });

  it('should compare five missions without a notice', async () => {
    await answer(missions(MIN_MISSIONS));

    expect(page().querySelector('.notice')).toBeNull();
    expect(page().querySelectorAll('.bar').length).toBe(MIN_MISSIONS);
    expect(page().querySelectorAll('tbody tr').length).toBe(MIN_MISSIONS);
    expect(texts('.tile dd')).toEqual(['5', '10 min 00 s', '20,0 m²', '–']);
  });

  it('should keep the eight most recent missions', async () => {
    await answer(missions(MAX_MISSIONS + 2));

    expect(texts('tbody th')).toEqual(['#3', '#4', '#5', '#6', '#7', '#8', '#9', '#10']);
  });

  it('should give each mission its own colour when an interrupted mission leaves a gap in the ids', async () => {
    const INTERRUPTED_ID = 3;
    const ids = Array.from({ length: MAX_MISSIONS + 1 }, (_, index) => index + 1).filter(
      (id) => id !== INTERRUPTED_ID,
    );
    await answer(ids.map((id) => mission(id, TRACKED)));

    const colors = [...page().querySelectorAll<HTMLElement>('.legend-key')].map(
      (key) => key.style.background,
    );
    expect(colors.length).toBe(MAX_MISSIONS);
    expect(new Set(colors).size).toBe(MAX_MISSIONS);
  });

  it('should draw the exploration rate of the missions that saved a map', async () => {
    await answer([mission(1), mission(2, { exploredAreaM2: null })]);

    expect(
      [...page().querySelectorAll('.bar')].map((bar) => spaced(bar.getAttribute('aria-label'))),
    ).toEqual(['Mission 1 : 2,0 m²/min']);
    expect(texts('tbody tr:nth-child(2) td')).toContain('–');
  });

  it('should show the figures of a column when it gets the focus', async () => {
    await answer([mission(1)]);

    page().querySelector('.bar')?.dispatchEvent(new Event('focus'));
    await fixture.whenStable();
    expect(texts('.tooltip-row')).toEqual([
      '2,0 m²/min vitesse',
      '20,0 m² explorés',
      '10 min 00 s de mission',
    ]);

    page().querySelector('.bar')?.dispatchEvent(new Event('blur'));
    await fixture.whenStable();
    expect(page().querySelector('.tooltip')).toBeNull();
  });

  it('should draw one battery line per mission that recorded its battery and distance', async () => {
    await answer([mission(1), mission(2, TRACKED), mission(2 + 1, TRACKED)]);

    expect(page().querySelectorAll('.line').length).toBe(2);
    expect(texts('.legend li')).toEqual(['Mission 2', 'Mission 3']);
    expect(texts('tbody tr:nth-child(2) td').slice(-TRACKED_COLUMNS)).toEqual([
      '40,0 m',
      '8,0 %',
      '5,0 m/%',
    ]);
  });

  it('should explain an empty battery chart instead of drawing it', async () => {
    await answer([mission(1)]);

    expect(page().querySelector('.line')).toBeNull();
    expect(texts('.card .message')[0]).toContain('relevés de batterie et de distance');
  });

  it('should say when the backend cannot be reached', async () => {
    http.expectOne(ANALYSIS_URL).flush('', { status: 503, statusText: 'Service Unavailable' });
    await fixture.whenStable();

    expect(texts('.message-error')).toEqual([BACKEND_UNREACHABLE_MESSAGE]);
  });
});
