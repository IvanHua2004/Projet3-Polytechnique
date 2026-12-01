import { provideHttpClient } from '@angular/common/http';
import { HttpTestingController, provideHttpClientTesting } from '@angular/common/http/testing';
import { Component } from '@angular/core';
import { ComponentFixture, TestBed } from '@angular/core/testing';
import { provideRouter } from '@angular/router';
import { DashboardHeader } from '@app/components/dashboard-header/dashboard-header';
import { ApiEndpoint } from '@app/constants/const/api.const';
import { MissionSort } from '@app/constants/types/mission-sort.type';
import { SortOrder } from '@app/constants/types/sort-order.type';
import { environment } from '@environments/environment';
import { MissionHistoryPage } from './mission-history-page';
import { MAP, MISSIONS } from './mission-history-page.fixture';

const MISSIONS_URL = `${environment.apiUrl}${ApiEndpoint.Missions}`;
const DEFAULT_LIMIT = '10';
const TOTAL = 25;

function listUrl(limit = DEFAULT_LIMIT, sort = MissionSort.Date, order = SortOrder.Descending): string {
  return `${MISSIONS_URL}?limit=${limit}&sort=${sort}&order=${order}`;
}

@Component({ selector: 'app-dashboard-header', template: '' })
class DashboardHeaderStub {}

describe('MissionHistoryPage pagination and export', () => {
  let fixture: ComponentFixture<MissionHistoryPage>;
  let http: HttpTestingController;

  beforeEach(() => {
    TestBed.configureTestingModule({
      providers: [provideHttpClient(), provideHttpClientTesting(), provideRouter([])],
    });
    TestBed.overrideComponent(MissionHistoryPage, {
      remove: { imports: [DashboardHeader] },
      add: { imports: [DashboardHeaderStub] },
    });
    http = TestBed.inject(HttpTestingController);
    fixture = TestBed.createComponent(MissionHistoryPage);
    TestBed.tick();
  });

  afterEach(() => http.verify());

  function page(): HTMLElement {
    return fixture.nativeElement as HTMLElement;
  }

  function text(selector: string): string {
    return page().querySelector(selector)?.textContent?.trim().replace(/\s+/g, ' ') ?? '';
  }

  async function answer(url: string, body: object): Promise<void> {
    http.expectOne(url).flush(body);
    await fixture.whenStable();
  }

  async function click(button: HTMLButtonElement): Promise<void> {
    button.click();
    TestBed.tick();
  }

  function sortButton(label: string): HTMLButtonElement {
    const buttons = [...page().querySelectorAll<HTMLButtonElement>('.sort-btn')];
    return buttons.filter((button) => button.textContent?.trim().startsWith(label))[0];
  }

  it('should paginate missions when total exceeds the selected limit', async () => {
    await answer(listUrl(), { missions: MISSIONS, total: TOTAL });

    expect(text('.page-info')).toBe('Page 1 sur 3');
    const [prevBtn, nextBtn] = [...page().querySelectorAll<HTMLButtonElement>('.page-btn')];
    expect(prevBtn.disabled).toBe(true);
    expect(nextBtn.disabled).toBe(false);

    await click(nextBtn);
    await answer(`${listUrl()}&page=2`, { missions: MISSIONS, total: TOTAL });
    expect(text('.page-info')).toBe('Page 2 sur 3');

    await click(sortButton('Distance'));
    await answer(listUrl(DEFAULT_LIMIT, MissionSort.Distance, SortOrder.Descending), {
      missions: MISSIONS,
      total: TOTAL,
    });
    expect(text('.page-info')).toBe('Page 1 sur 3');
  });

  it('should expose pgm and yaml export links when a saved map is displayed', async () => {
    await answer(listUrl(), { missions: MISSIONS, total: TOTAL });

    await click(page().querySelectorAll<HTMLButtonElement>('.mission-row')[0]);
    const { startedAt, duration, robots, status } = MISSIONS.filter((mission) => mission.id === 2)[0];
    http.expectOne(`${MISSIONS_URL}/2/logs`).flush({
      id: 2,
      startedAt,
      events: [],
      distances: {},
      duration,
      robots,
      status,
      semanticObjects: [],
    });
    http.expectOne(`${MISSIONS_URL}/2/map`).flush(MAP);
    await fixture.whenStable();

    const links = [...page().querySelectorAll<HTMLAnchorElement>('.export-btn')];
    expect(links.map((link) => link.textContent?.trim())).toEqual(['Exporter .pgm', 'Exporter .yaml']);
    expect(links[0].getAttribute('href')).toBe(`${MISSIONS_URL}/2/map/pgm`);
    expect(links[1].getAttribute('href')).toBe(`${MISSIONS_URL}/2/map/yaml`);
    expect(text('.map-meta')).toContain('2 × 1 px');
  });
});
