import { provideHttpClient } from '@angular/common/http';
import { HttpTestingController, provideHttpClientTesting } from '@angular/common/http/testing';
import { Component } from '@angular/core';
import { ComponentFixture, TestBed } from '@angular/core/testing';
import { provideRouter } from '@angular/router';
import { DashboardHeader } from '@app/components/dashboard-header/dashboard-header';
import { ApiEndpoint } from '@app/constants/const/api.const';
import { BACKEND_UNREACHABLE_MESSAGE } from '@app/constants/const/mission.const';
import { ContractState } from '@app/constants/types/contract-state.type';
import { MissionSort } from '@app/constants/types/mission-sort.type';
import { RobotStatus } from '@app/constants/types/robot-status.type';
import { SortOrder } from '@app/constants/types/sort-order.type';
import { environment } from '@environments/environment';
import { MissionHistoryPage } from './mission-history-page';

const MISSIONS_URL = `${environment.apiUrl}${ApiEndpoint.Missions}`;
const MISSIONS = [
  { id: 2, startedAt: '2026-10-30T18:02:11+00:00', eventCount: 2, distance: 19.85, duration: 125, robots: ['go2_1', 'go2_2'] },
  { id: 1, startedAt: '2026-10-29T09:00:00+00:00', eventCount: 1, distance: null, duration: null, robots: ['go2_1'] },
];
const DEFAULT_LIMIT = '10';

function listUrl(limit = DEFAULT_LIMIT, sort = MissionSort.Date, order = SortOrder.Descending): string {
  return `${MISSIONS_URL}?${limit === '' ? '' : `limit=${limit}&`}sort=${sort}&order=${order}`;
}

const EVENT_AT = '2026-10-30T18:02:15+00:00';
const FIRST_ROBOT = 'go2_1';
const SECOND_ROBOT = 'go2_2';
const DISTANCES = { [FIRST_ROBOT]: 12.35, [SECOND_ROBOT]: 7.5 };
const MAP = {
  image: 'data:image/png;base64,iVBORw0KGgo=',
  width: 2,
  height: 1,
  resolution: 0.05,
  origin: { x: -6.1, y: -5.1 },
};

// The real header fetches the robots and opens the live socket: neither is this page's to test.
@Component({ selector: 'app-dashboard-header', template: '' })
class DashboardHeaderStub {}

describe('MissionHistoryPage', () => {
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
  ): Promise<void> {
    const { startedAt, duration, robots } = MISSIONS.filter((mission) => mission.id === id)[0];
    http.expectOne(`${MISSIONS_URL}/${id}/logs`).flush({ id, startedAt, events, distances, duration, robots });
    flushMap(id, map);
    await fixture.whenStable();
  }

  async function click(button: HTMLButtonElement): Promise<void> {
    button.click();
    TestBed.tick();
  }

  it('should list the ten most recent missions by default, without asking for their events', async () => {
    await answerList();

    expect(buttonLabelled('10').getAttribute('aria-pressed')).toBe('true');
    expect(text('.mission-total')).toBe('2 sur 37 missions');
    expect(page().querySelectorAll('.mission-row').length).toBe(2);
    expect(text('.mission-count')).toBe('2 événements');
    expect(page().querySelector('.mission-log')).toBeNull();
  });

  it('should ask for the number of missions the filter says', async () => {
    await answerList();

    await click(buttonLabelled('50'));
    await answerList(listUrl('50'));
    expect(buttonLabelled('50').getAttribute('aria-pressed')).toBe('true');
    expect(buttonLabelled('10').getAttribute('aria-pressed')).toBe('false');

    await click(buttonLabelled('Toutes'));
    await answerList(listUrl(''));
    expect(buttonLabelled('Toutes').getAttribute('aria-pressed')).toBe('true');
  });

  it('should show the events of an opened mission as the lines of its log file, in local time', async () => {
    await answerList();

    await click(missionRow(0));
    await answerMission(2, [
      { robot: 'go2_1', event: ContractState.Exploring, at: EVENT_AT },
      { robot: 'go2_2', event: ContractState.Returning, at: EVENT_AT },
    ]);

    expect(missionRow(0).getAttribute('aria-expanded')).toBe('true');
    const lines = [...page().querySelectorAll('.event-log li')].map((line) => line.textContent?.trim().replace(/\s+/g, ' ') ?? '');
    expect(lines.length).toBe(2);
    const [, robot, event, shownAt] = /^(\S+) : (\S+) (\d{4}-\d{2}-\d{2} \d{1,2}:\d{2}:\d{2} [AP]M)$/.exec(lines[0]) ?? [];
    expect([robot, event]).toEqual(['go2_1', ContractState.Exploring]);
    // Without an offset, Date reads shownAt as local time: it is the same instant only if it was shown in local time.
    expect(new Date(shownAt).getTime()).toBe(new Date(EVENT_AT).getTime());
  });

  it('should colour an event like the status of its state on the dashboard', async () => {
    await answerList();

    await click(missionRow(0));
    await answerMission(2, [{ robot: 'go2_1', event: ContractState.Error, at: EVENT_AT }]);

    expect(page().querySelector(`.event-log .status-${RobotStatus.Maintenance}`)?.textContent).toBe(ContractState.Error);
  });

  it('should close an opened mission, and fetch its events and map again when it is reopened', async () => {
    await answerList();

    await click(missionRow(0));
    await answerMission(2, []);
    expect(page().querySelector('.mission-log')).not.toBeNull();

    await click(missionRow(0));
    await fixture.whenStable();
    expect(page().querySelector('.mission-log')).toBeNull();

    // Still running the first time, over the second: its map is there now.
    await click(missionRow(0));
    await answerMission(2, [], MAP);
    expect(text('.event-log')).toBe('Aucun événement enregistré pour cette mission.');
    expect(page().querySelector<HTMLImageElement>('.mission-map-image')?.src).toBe(MAP.image);
  });

  it('should not show the events of the previous mission while the next one loads', async () => {
    await answerList();

    await click(missionRow(0));
    await answerMission(2, [{ robot: 'go2_1', event: ContractState.Exploring, at: EVENT_AT }], MAP);

    await click(missionRow(1));
    expect(page().querySelectorAll('.mission-log').length).toBe(1);
    expect(page().querySelector('.event-log')).toBeNull();
    expect(page().querySelector('.mission-map-image')).toBeNull();
    expect(text('.mission-events')).toBe('Chargement…');
    expect(text('.mission-map')).toBe('Chargement de la carte…');
    await answerMission(1, []);
  });

  it('should show the start time of a mission on a 12-hour clock', async () => {
    await answerList();

    expect(text('.mission-time')).toMatch(/^\d{1,2}:\d{2} [AP]M$/);
  });

  it('should show the robots of each mission, and the duration of those that have one', async () => {
    await answerList();

    expect(missionRow(0).querySelector('.mission-robots')?.textContent?.trim()).toBe('go2_1, go2_2');
    expect(missionRow(0).querySelector('.mission-duration')?.textContent?.trim()).toBe('2 min 5 s');
    expect(missionRow(1).querySelector('.mission-robots')?.textContent?.trim()).toBe('go2_1');
    expect(missionRow(1).querySelector('.mission-duration')).toBeNull();
  });

  it('should show the duration and the robots of an opened mission', async () => {
    await answerList();

    await click(missionRow(0));
    await answerMission(2, []);

    const lines = [...page().querySelectorAll('.mission-summary li')].map((line) => line.textContent?.trim().replace(/\s+/g, ' ') ?? '');
    expect(lines).toEqual(['Durée : 2 min 5 s', 'Robots : go2_1, go2_2']);
  });

  it('should sort by the attribute clicked, most first, and reverse the order on a second click', async () => {
    await answerList();
    expect(sortButton('Date').getAttribute('aria-pressed')).toBe('true');

    await click(sortButton('Durée'));
    await answerList(listUrl(DEFAULT_LIMIT, MissionSort.Duration));
    expect(sortButton('Durée').getAttribute('aria-pressed')).toBe('true');
    expect(sortButton('Date').getAttribute('aria-pressed')).toBe('false');
    expect(sortButton('Durée').textContent).toContain('↓');

    await click(sortButton('Durée'));
    await answerList(listUrl(DEFAULT_LIMIT, MissionSort.Duration, SortOrder.Ascending));
    expect(sortButton('Durée').textContent).toContain('↑');

    await click(sortButton('Distance'));
    await answerList(listUrl(DEFAULT_LIMIT, MissionSort.Distance));
    expect(sortButton('Distance').textContent).toContain('↓');
  });

  it('should show the total distance of a mission that has one, and none for the others', async () => {
    await answerList();

    expect(missionRow(0).querySelector('.mission-distance')?.textContent?.trim()).toBe('19.9 m');
    expect(missionRow(1).querySelector('.mission-distance')).toBeNull();
  });

  it('should show the distance each robot travelled in an opened mission', async () => {
    await answerList();

    await click(missionRow(0));
    await answerMission(2, [], null, DISTANCES);

    const lines = [...page().querySelectorAll('.distance-list li')].map((line) => line.textContent?.trim().replace(/\s+/g, ' ') ?? '');
    expect(lines).toEqual(['go2_1 : 12.4 m parcourus', 'go2_2 : 7.5 m parcourus']);
  });

  it('should show no distance for an opened mission that has none', async () => {
    await answerList();

    await click(missionRow(1));
    await answerMission(1, []);

    expect(page().querySelectorAll('.distance-list li').length).toBe(0);
  });

  it('should show the map saved at the end of an opened mission', async () => {
    await answerList();

    await click(missionRow(0));
    await answerMission(2, [], MAP);

    expect(page().querySelector<HTMLImageElement>('.mission-map-image')?.src).toBe(MAP.image);
  });

  it('should say so when a mission has no map saved', async () => {
    await answerList();

    await click(missionRow(0));
    await answerMission(2, []);

    expect(page().querySelector('.mission-map-image')).toBeNull();
    expect(text('.mission-map')).toBe('Aucune carte enregistrée pour cette mission.');
  });

  it('should say so when the map of a mission cannot be fetched, and still show its events', async () => {
    await answerList();

    await click(missionRow(0));
    http.expectOne(`${MISSIONS_URL}/2/logs`).flush({
      id: 2,
      startedAt: MISSIONS[0].startedAt,
      events: [{ robot: 'go2_1', event: ContractState.Exploring, at: EVENT_AT }],
      distances: {},
      duration: MISSIONS[0].duration,
      robots: MISSIONS[0].robots,
    });
    http.expectOne(`${MISSIONS_URL}/2/map`).error(new ProgressEvent('error'));
    await fixture.whenStable();

    expect(text('.mission-map')).toBe(BACKEND_UNREACHABLE_MESSAGE);
    expect(page().querySelectorAll('.event-log li').length).toBe(1);
  });

  it('should keep only the answer to the latest filter', async () => {
    await answerList();

    await click(buttonLabelled('50'));
    const slowAnswer = http.expectOne(listUrl('50'));
    await click(buttonLabelled('100'));

    expect(slowAnswer.cancelled).toBe(true);
    await answerList(listUrl('100'));
    expect(buttonLabelled('100').getAttribute('aria-pressed')).toBe('true');
  });

  it('should say so when no mission has been recorded', async () => {
    await answer(listUrl(), { missions: [], total: 0 });

    expect(text('.missions')).toBe('Aucune mission enregistrée pour le moment.');
    expect(page().querySelector('.mission-total')).toBeNull();
  });

  it('should say so when the backend is unreachable', async () => {
    http.expectOne(listUrl()).error(new ProgressEvent('error'));
    await fixture.whenStable();

    expect(text('.message-error')).toBe(BACKEND_UNREACHABLE_MESSAGE);
  });

  it('should say so when the events of a mission cannot be fetched', async () => {
    await answerList();

    await click(missionRow(0));
    http.expectOne(`${MISSIONS_URL}/2/logs`).error(new ProgressEvent('error'));
    flushMap(2, null);
    await fixture.whenStable();

    expect(text('.mission-events')).toBe(BACKEND_UNREACHABLE_MESSAGE);
  });
});
