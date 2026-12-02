import { provideHttpClient } from '@angular/common/http';
import { HttpTestingController, provideHttpClientTesting } from '@angular/common/http/testing';
import { Component } from '@angular/core';
import { ComponentFixture, TestBed } from '@angular/core/testing';
import { provideRouter } from '@angular/router';
import { DashboardHeader } from '@app/components/dashboard-header/dashboard-header';
import { ApiEndpoint } from '@app/constants/const/api.const';
import { MissionSort } from '@app/constants/types/mission-sort.type';
import { MissionStatus } from '@app/constants/types/mission-status.type';
import { SortOrder } from '@app/constants/types/sort-order.type';
import { MissionHistoryService } from '@app/services/mission-history.service';
import { environment } from '@environments/environment';
import { MissionHistoryPage } from './mission-history-page';
import { MISSIONS } from './mission-history-page.fixture';

const MISSIONS_URL = `${environment.apiUrl}${ApiEndpoint.Missions}`;
const DEFAULT_LIMIT = '10';
const TOTAL = 37;
const CONFLICT_STATUS = 409;
const NOT_FOUND_STATUS = 404;

function listUrl(
  limit = DEFAULT_LIMIT,
  sort = MissionSort.Date,
  order = SortOrder.Descending,
): string {
  return `${MISSIONS_URL}?limit=${limit}&sort=${sort}&order=${order}`;
}

@Component({ selector: 'app-dashboard-header', template: '' })
class DashboardHeaderStub {}

describe('MissionHistoryPage deletion', () => {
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

  function missionRow(index: number): HTMLButtonElement {
    return page().querySelectorAll<HTMLButtonElement>('.mission-row')[index];
  }

  function findButton(selector: string): HTMLButtonElement {
    return page().querySelector(selector) as HTMLButtonElement;
  }

  function checkbox(index: number): HTMLInputElement {
    return page().querySelectorAll<HTMLInputElement>('.mission .mission-select')[index];
  }

  async function click(button: HTMLButtonElement): Promise<void> {
    button.click();
    TestBed.tick();
  }

  async function check(box: HTMLInputElement): Promise<void> {
    box.click();
    TestBed.tick();
  }

  async function answer(url: string, body: object): Promise<void> {
    http.expectOne(url).flush(body);
    await fixture.whenStable();
  }

  async function answerList(url = listUrl()): Promise<void> {
    await answer(url, { missions: MISSIONS, total: TOTAL });
  }

  async function answerMission(id: number, events: object[]): Promise<void> {
    const { startedAt, duration, robots, status } = MISSIONS.filter(
      (mission) => mission.id === id,
    )[0];
    http.expectOne(`${MISSIONS_URL}/${id}/logs`).flush({
      id,
      startedAt,
      events,
      distances: {},
      duration,
      robots,
      status,
      semanticObjects: [],
    });
    http
      .expectOne(`${MISSIONS_URL}/${id}/map`)
      .flush({ status: 'error' }, { status: NOT_FOUND_STATUS, statusText: 'Not Found' });
    await fixture.whenStable();
  }

  it('should delete an opened mission on a second click, and fetch the list again', async () => {
    await answerList();
    await click(missionRow(0));
    await answerMission(2, []);

    await click(findButton('.delete-one'));
    expect(text('.mission-actions .confirm-text')).toBe('Supprimer cette mission et son journal ?');
    await click(findButton('.mission-actions .danger-btn:not(.outline)'));
    const request = http.expectOne(`${MISSIONS_URL}/2`);
    expect(request.request.method).toBe('DELETE');
    request.flush({ id: 2, message: 'Mission 2 supprimée' });
    TestBed.tick();
    await answerList();

    expect(text('.delete-result')).toBe('Mission 2 supprimée');
    expect(page().querySelector('.mission-actions')).toBeNull();
  });

  it('should not offer to delete a mission still running', async () => {
    await answer(listUrl(), {
      missions: [{ ...MISSIONS[0], status: MissionStatus.InProgress }],
      total: 1,
    });
    await click(missionRow(0));
    await answerMission(2, []);

    expect(findButton('.delete-one').disabled).toBe(true);
  });

  it('should delete every finished mission at once', async () => {
    await answerList();

    await click(findButton('.delete-all'));
    await click(findButton('.delete-tools .danger-btn:not(.outline)'));
    const request = http.expectOne(MISSIONS_URL);
    expect(request.request.method).toBe('DELETE');
    request.flush({ deleted: 2, message: '2 mission(s) supprimée(s)' });
    TestBed.tick();
    await answerList();

    expect(text('.delete-result')).toBe('2 mission(s) supprimée(s)');
  });

  it('should say why a deletion was refused', async () => {
    await answerList();

    await click(findButton('.delete-all'));
    await click(findButton('.delete-tools .danger-btn:not(.outline)'));
    http
      .expectOne(MISSIONS_URL)
      .flush({ message: 'mission en cours' }, { status: CONFLICT_STATUS, statusText: 'Conflict' });
    await fixture.whenStable();

    expect(text('.delete-result')).toBe('Refusé : mission en cours');
  });

  it('should delete nothing when the deletion is cancelled', async () => {
    await answerList();

    await click(findButton('.delete-all'));
    await click(findButton('.delete-tools .secondary-btn'));

    expect(page().querySelector('.delete-tools .confirm-text')).toBeNull();
  });

  it('should delete only the missions checked, on a second click', async () => {
    await answerList();
    expect(page().querySelector('.delete-selection')).toBeNull();

    await check(checkbox(1));
    expect(findButton('.delete-selection').textContent).toContain('Supprimer la sélection (1)');
    await click(findButton('.delete-selection'));
    expect(text('.delete-tools .confirm-text')).toBe('Supprimer 1 mission et son journal ?');
    await click(findButton('.delete-tools .danger-btn:not(.outline)'));
    const request = http.expectOne(`${MISSIONS_URL}?ids=1`);
    expect(request.request.method).toBe('DELETE');
    request.flush({ deleted: 1, message: '1 mission(s) supprimée(s)' });
    TestBed.tick();
    await answerList();

    expect(text('.delete-result')).toBe('1 mission(s) supprimée(s)');
    expect(page().querySelector('.delete-selection')).toBeNull();
  });

  it('should check every finished mission at once, but not one still running', async () => {
    await answer(listUrl(), {
      missions: [{ ...MISSIONS[0], status: MissionStatus.InProgress }, MISSIONS[1]],
      total: 2,
    });

    expect(checkbox(0).disabled).toBe(true);
    await check(page().querySelector('.select-all') as HTMLInputElement);

    expect(checkbox(1).checked).toBe(true);
    expect(findButton('.delete-selection').textContent).toContain('(1)');
  });

  it('should forget a checked mission that starts running, and close its confirmation', async () => {
    await answerList();
    await check(checkbox(1));
    await click(findButton('.delete-selection'));

    TestBed.inject(MissionHistoryService).notifyChanged();
    TestBed.tick();
    await answer(listUrl(), {
      missions: [MISSIONS[0], { ...MISSIONS[1], status: MissionStatus.InProgress }],
      total: 2,
    });

    expect(page().querySelector('.delete-tools .confirm-text')).toBeNull();
    expect(page().querySelector('.delete-selection')).toBeNull();
    expect(checkbox(1).checked).toBe(false);
  });
});
