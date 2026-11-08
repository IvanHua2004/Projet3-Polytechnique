import { provideHttpClient } from '@angular/common/http';
import { HttpTestingController, provideHttpClientTesting } from '@angular/common/http/testing';
import { Component } from '@angular/core';
import { ComponentFixture, TestBed } from '@angular/core/testing';
import { provideRouter } from '@angular/router';
import { DashboardHeader } from '@app/components/dashboard-header/dashboard-header';
import { ApiEndpoint } from '@app/constants/const/api.const';
import { BACKEND_UNREACHABLE_MESSAGE } from '@app/constants/const/mission.const';
import { ContractState } from '@app/constants/types/contract-state.type';
import { RobotStatus } from '@app/constants/types/robot-status.type';
import { environment } from '@environments/environment';
import { MissionHistoryPage } from './mission-history-page';

const MISSIONS_URL = `${environment.apiUrl}${ApiEndpoint.Missions}`;
const MISSIONS = [
  { id: 2, startedAt: '2026-10-30T18:02:11+00:00', eventCount: 2 },
  { id: 1, startedAt: '2026-10-29T09:00:00+00:00', eventCount: 1 },
];
const EVENT_AT = '2026-10-30T18:02:15+00:00';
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

  async function answerList(url = `${MISSIONS_URL}?limit=10`): Promise<void> {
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
  async function answerMission(id: number, events: object[], map: object | null = null): Promise<void> {
    const startedAt = MISSIONS.filter((mission) => mission.id === id)[0].startedAt;
    http.expectOne(`${MISSIONS_URL}/${id}/logs`).flush({ id, startedAt, events });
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
    await answerList(`${MISSIONS_URL}?limit=50`);
    expect(buttonLabelled('50').getAttribute('aria-pressed')).toBe('true');
    expect(buttonLabelled('10').getAttribute('aria-pressed')).toBe('false');

    await click(buttonLabelled('Toutes'));
    await answerList(MISSIONS_URL);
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
    const [, robot, event, shownAt] = /^(\S+) : (\S+) (\d{4}-\d{2}-\d{2}T\d{2}:\d{2}:\d{2})$/.exec(lines[0]) ?? [];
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
    expect(text('.mission-events')).toBe('Aucun événement enregistré pour cette mission.');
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
    });
    http.expectOne(`${MISSIONS_URL}/2/map`).error(new ProgressEvent('error'));
    await fixture.whenStable();

    expect(text('.mission-map')).toBe(BACKEND_UNREACHABLE_MESSAGE);
    expect(page().querySelectorAll('.event-log li').length).toBe(1);
  });

  it('should keep only the answer to the latest filter', async () => {
    await answerList();

    await click(buttonLabelled('50'));
    const slowAnswer = http.expectOne(`${MISSIONS_URL}?limit=50`);
    await click(buttonLabelled('100'));

    expect(slowAnswer.cancelled).toBe(true);
    await answerList(`${MISSIONS_URL}?limit=100`);
    expect(buttonLabelled('100').getAttribute('aria-pressed')).toBe('true');
  });

  it('should say so when no mission has been recorded', async () => {
    await answer(`${MISSIONS_URL}?limit=10`, { missions: [], total: 0 });

    expect(text('.missions')).toBe('Aucune mission enregistrée pour le moment.');
    expect(page().querySelector('.mission-total')).toBeNull();
  });

  it('should say so when the backend is unreachable', async () => {
    http.expectOne(`${MISSIONS_URL}?limit=10`).error(new ProgressEvent('error'));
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
