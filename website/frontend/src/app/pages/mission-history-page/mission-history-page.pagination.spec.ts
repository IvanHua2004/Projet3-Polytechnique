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
import { MISSIONS } from './mission-history-page.fixture';

const MISSIONS_URL = `${environment.apiUrl}${ApiEndpoint.Missions}`;
const DEFAULT_LIMIT = '10';
const TOTAL = 25;

function listUrl(limit = DEFAULT_LIMIT, sort = MissionSort.Date, order = SortOrder.Descending): string {
  return `${MISSIONS_URL}?limit=${limit}&sort=${sort}&order=${order}`;
}

@Component({ selector: 'app-dashboard-header', template: '' })
class DashboardHeaderStub {}

describe('MissionHistoryPage pagination', () => {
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

  it('should return to the first page after deleting the only mission on the last page', async () => {
    await answer(listUrl(), { missions: MISSIONS, total: 11 });

    await click(page().querySelectorAll<HTMLButtonElement>('.page-btn')[1]);
    await answer(`${listUrl()}&page=2`, { missions: [MISSIONS[0]], total: 11 });

    const missionCheckbox = page().querySelector<HTMLInputElement>('.mission-select:not(.select-all)');
    missionCheckbox?.click();
    TestBed.tick();
    await click(page().querySelector<HTMLButtonElement>('.delete-selection')!);
    await click(page().querySelector<HTMLButtonElement>('.delete-tools .danger-btn:not(.outline)')!);

    http.expectOne(`${MISSIONS_URL}?ids=2`).flush({ deleted: 1, message: '1 mission supprimée' });
    TestBed.tick();
    await answer(listUrl(), { missions: MISSIONS, total: 10 });

    expect(page().querySelector('.empty-state')).toBeNull();
    expect(page().querySelector('.pagination')).toBeNull();
    expect(page().querySelectorAll('.mission-row').length).toBe(MISSIONS.length);
  });
});
