import { provideHttpClient } from '@angular/common/http';
import { HttpTestingController, provideHttpClientTesting } from '@angular/common/http/testing';
import { Component } from '@angular/core';
import { ComponentFixture, TestBed } from '@angular/core/testing';
import { provideRouter } from '@angular/router';
import { DashboardHeader } from '@app/components/dashboard-header/dashboard-header';
import { ApiEndpoint } from '@app/constants/const/api.const';
import { ROBOT_STATUS_LABEL, STATUS_FOR_STATE } from '@app/constants/const/robot.const';
import { ContractState } from '@app/constants/types/contract-state.type';
import { MissionSort } from '@app/constants/types/mission-sort.type';
import { SortOrder } from '@app/constants/types/sort-order.type';
import { environment } from '@environments/environment';
import { MissionHistoryPage } from './mission-history-page';
import { MISSIONS } from './mission-history-page.fixture';

export const MISSIONS_URL = `${environment.apiUrl}${ApiEndpoint.Missions}`;
export const DEFAULT_LIMIT = '10';

// How the log shows a robot state: its dashboard label, in capitals.
export function stateLabel(state: ContractState): string {
  const status = STATUS_FOR_STATE.get(state);
  return status === undefined ? state : ROBOT_STATUS_LABEL[status].toUpperCase();
}

export function listUrl(
  limit = DEFAULT_LIMIT,
  sort = MissionSort.Date,
  order = SortOrder.Descending,
): string {
  return `${MISSIONS_URL}?${limit === '' ? '' : `limit=${limit}&`}sort=${sort}&order=${order}`;
}

export const EVENT_AT = '2026-10-30T18:02:15+00:00';
export const FIRST_ROBOT = 'go2_1';
export const SECOND_ROBOT = 'go2_2';
export const DISTANCES = { [FIRST_ROBOT]: 12.35, [SECOND_ROBOT]: 7.5 };

// The real header fetches the robots and opens the live socket: neither is this page's to test.
@Component({ selector: 'app-dashboard-header', template: '' })
class DashboardHeaderStub {}

export function useMissionHistoryPage() {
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

  function buttonLabelled(label: string): HTMLButtonElement {
    const buttons = [...page().querySelectorAll<HTMLButtonElement>('.limit-btn')];
    return buttons.filter((button) => button.textContent?.trim() === label)[0];
  }

  function cellTexts(line: Element): string {
    return [...line.children]
      .map((cell) => cell.textContent?.trim() ?? '')
      .filter((cell) => cell !== '')
      .join(' ');
  }

  function chips(row: HTMLElement): string[] {
    return [...row.querySelectorAll('.robot-chip')].map((chip) => chip.textContent?.trim() ?? '');
  }

  function missionRow(index: number): HTMLButtonElement {
    return page().querySelectorAll<HTMLButtonElement>('.mission-row')[index];
  }

  async function answer(url: string, body: object): Promise<void> {
    http.expectOne(url).flush(body);
    await fixture.whenStable();
  }

  function sortButton(label: string): HTMLButtonElement {
    const buttons = [...page().querySelectorAll<HTMLButtonElement>('.sort-btn')];
    return buttons.filter((button) => button.textContent?.trim().startsWith(label))[0];
  }

  async function answerList(url = listUrl()): Promise<void> {
    await answer(url, { missions: MISSIONS, total: 37 });
  }

  // null: the mission has no map, which the backend answers with a 404.
  function flushMap(id: number, map: object | null): void {
    const request = http.expectOne(`${MISSIONS_URL}/${id}/map`);
    if (map === null) {
      request.flush({ status: 'error' }, { status: 404, statusText: 'Not Found' });
    } else {
      request.flush(map);
    }
  }

  // An opened mission asks for its log and its map at once, and is stable only once both have answered.
  async function answerMission(
    id: number,
    events: object[],
    map: object | null = null,
    distances: Record<string, number> = {},
    semanticObjects: object[] = [],
  ): Promise<void> {
    const { startedAt, duration, robots, status } = MISSIONS.filter(
      (mission) => mission.id === id,
    )[0];
    http
      .expectOne(`${MISSIONS_URL}/${id}/logs`)
      .flush({ id, startedAt, events, distances, duration, robots, status, semanticObjects });
    flushMap(id, map);
    await fixture.whenStable();
  }

  async function click(button: HTMLButtonElement): Promise<void> {
    button.click();
    TestBed.tick();
  }

  function findButton(selector: string): HTMLButtonElement {
    const button = page().querySelector<HTMLButtonElement>(selector);
    if (button === null) {
      throw new Error(`Expected button matching selector: ${selector}`);
    }
    return button;
  }

  return {
    httpMock: () => http,
    whenStable: () => fixture.whenStable(),
    page,
    text,
    buttonLabelled,
    cellTexts,
    chips,
    missionRow,
    answer,
    sortButton,
    answerList,
    flushMap,
    answerMission,
    click,
    findButton,
  };
}
