import { formatDate } from '@angular/common';
import { provideHttpClient } from '@angular/common/http';
import { HttpTestingController, provideHttpClientTesting } from '@angular/common/http/testing';
import { Component } from '@angular/core';
import { ComponentFixture, TestBed } from '@angular/core/testing';
import { provideRouter } from '@angular/router';
import { DashboardHeader } from '@app/components/dashboard-header/dashboard-header';
import { ApiEndpoint } from '@app/constants/const/api.const';
import { FULL_PERCENT } from '@app/constants/const/map.const';
import { BACKEND_UNREACHABLE_MESSAGE, EVENT_TIME_FORMAT } from '@app/constants/const/mission.const';
import { ROBOT_STATUS_LABEL, STATUS_FOR_STATE } from '@app/constants/const/robot.const';
import { SAFETY_CAUSE_LABEL } from '@app/constants/const/safety-alert.const';
import { ContractState } from '@app/constants/types/contract-state.type';
import { MissionSort } from '@app/constants/types/mission-sort.type';
import { MissionKind } from '@app/constants/types/mission-kind.type';
import { MissionStatus } from '@app/constants/types/mission-status.type';
import { RobotStatus } from '@app/constants/types/robot-status.type';
import { SafetyCause } from '@app/constants/types/safety-cause.type';
import { SortOrder } from '@app/constants/types/sort-order.type';
import { MissionHistoryService } from '@app/services/mission-history.service';
import { environment } from '@environments/environment';
import { MissionHistoryPage } from './mission-history-page';
import { MAP, MISSIONS } from './mission-history-page.fixture';

const MISSIONS_URL = `${environment.apiUrl}${ApiEndpoint.Missions}`;
const DEFAULT_LIMIT = '10';

// How the log shows a robot state: its dashboard label, in capitals.
function stateLabel(state: ContractState): string {
  const status = STATUS_FOR_STATE.get(state);
  return status === undefined ? state : ROBOT_STATUS_LABEL[status].toUpperCase();
}

function listUrl(limit = DEFAULT_LIMIT, sort = MissionSort.Date, order = SortOrder.Descending): string {
  return `${MISSIONS_URL}?${limit === '' ? '' : `limit=${limit}&`}sort=${sort}&order=${order}`;
}

const EVENT_AT = '2026-10-30T18:02:15+00:00';
const FIRST_ROBOT = 'go2_1';
const SECOND_ROBOT = 'go2_2';
const DISTANCES = { [FIRST_ROBOT]: 12.35, [SECOND_ROBOT]: 7.5 };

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
    const { startedAt, duration, robots, status } = MISSIONS.filter((mission) => mission.id === id)[0];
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
    return page().querySelector(selector) as HTMLButtonElement;
  }

  it('should list the ten most recent missions by default, without asking for their events', async () => {
    await answerList();

    expect(buttonLabelled('10').getAttribute('aria-pressed')).toBe('true');
    expect(text('.mission-total')).toBe('2 sur 37 missions');
    expect(page().querySelectorAll('.mission-row').length).toBe(2);
    expect(text('.mission-count')).toBe('2 événements');
    expect([...page().querySelectorAll('.mission-kind')].map((kind) => kind.textContent)).toEqual([
      'Exploration',
      'Exploration',
    ]);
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
    const columns = [...page().querySelectorAll('.event-column')];
    expect(columns.map((column) => column.querySelector('.event-robot')?.textContent?.trim())).toEqual(['go2_1', 'go2_2']);
    const states = columns.map((column) => [...column.querySelectorAll('.event-state')].map((state) => state.textContent?.trim()));
    expect(states).toEqual([[stateLabel(ContractState.Exploring)], [stateLabel(ContractState.Returning)]]);
    const firstTime = columns[0].querySelector('.event-time')?.textContent?.trim();
    expect(firstTime).toBe(formatDate(EVENT_AT, EVENT_TIME_FORMAT, 'en-US'));
  });

  it('should light the dot of the state each robot is in now, and make it live while the mission runs', async () => {
    await answerList();

    await click(missionRow(0));
    await answerMission(2, [
      { robot: 'go2_1', event: ContractState.Exploring, at: EVENT_AT },
      { robot: 'go2_1', event: ContractState.Idle, at: EVENT_AT },
      { robot: 'go2_2', event: ContractState.Exploring, at: EVENT_AT },
    ]);

    const events = [...page().querySelectorAll('.event-column')].map((column) => [...column.querySelectorAll('.event')]);
    expect(events.map((column) => column.map((event) => event.classList.contains('is-current')))).toEqual([
      [false, true],
      [true],
    ]);
    expect(events[0][1].classList).toContain(`status-${RobotStatus.Online}`);
    expect(page().querySelector('.event.is-live')).toBeNull();
  });

  it('should colour an event like the status of its state on the dashboard', async () => {
    await answerList();

    await click(missionRow(0));
    await answerMission(2, [{ robot: 'go2_1', event: ContractState.Error, at: EVENT_AT }]);

    expect(page().querySelector(`.event-state.status-${RobotStatus.Maintenance}`)?.textContent).toBe(stateLabel(ContractState.Error));
  });

  it('should spell out an alert among the events, with where the hazard is', async () => {
    await answerList();

    await click(missionRow(0));
    await answerMission(2, [{ robot: 'go2_2', event: 'ALERT_CLIFF', at: EVENT_AT, position: { x: 68.77, y: -0.2 } }]);

    expect(text('.event-state.event-alert')).toBe(SAFETY_CAUSE_LABEL[SafetyCause.Cliff].toUpperCase());
    expect(text('.event-detail')).toBe('PRÈS DE (68,8 ; -0,2)');
  });

  it('should say why a robot went into maintenance', async () => {
    await answerList();

    await click(missionRow(0));
    await answerMission(2, [{ robot: 'go2_1', event: ContractState.Error, at: EVENT_AT, reason: 'Robot fell over (roll 88 deg, pitch 2 deg)' }]);

    expect(text('.event-detail')).toBe('(ROBOT FELL OVER (ROLL 88 DEG, PITCH 2 DEG))');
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
    expect(text('.mission-map .message')).toBe('Chargement de la carte…');
    await answerMission(1, []);
  });

  it('should show the start time of a mission on a 12-hour clock', async () => {
    await answerList();

    expect(text('.mission-time')).toMatch(/^\d{1,2}:\d{2} [AP]M$/);
  });

  it('should show the robots of each mission, and the duration of those that have one', async () => {
    await answerList();

    expect(chips(missionRow(0))).toEqual(['go2_1', 'go2_2']);
    expect(missionRow(0).querySelector('.mission-duration')?.textContent?.trim()).toBe('2 min 5 s');
    expect(chips(missionRow(1))).toEqual(['go2_1']);
    expect(missionRow(1).querySelector('.mission-duration')).toBeNull();
  });

  it('should show the status of each mission', async () => {
    await answerList();

    expect(missionRow(0).querySelector('.mission-status')?.textContent?.trim()).toBe('Terminée');
    expect(missionRow(1).querySelector('.mission-status')?.textContent?.trim()).toBe('Interrompue');
    expect(missionRow(1).querySelector('.mission-status')?.classList).toContain('status-interrupted');
  });

  it('should label a mission whose robots are still starting', async () => {
    await answer(listUrl(), { missions: [{ ...MISSIONS[0], status: MissionStatus.Starting }], total: 1 });

    expect(missionRow(0).querySelector('.mission-status')?.textContent?.trim()).toBe('Démarrage');
    expect(missionRow(0).querySelector('.mission-status')?.classList).toContain('status-starting');
  });

  it('should fetch the missions again when the backend says they changed', async () => {
    await answerList();

    TestBed.inject(MissionHistoryService).notifyChanged();
    TestBed.tick();

    await answerList();
  });

  it('should fetch an opened mission again when the backend says the missions changed', async () => {
    await answerList();
    await click(missionRow(0));
    await answerMission(2, []);

    TestBed.inject(MissionHistoryService).notifyChanged();
    TestBed.tick();

    http.expectOne(listUrl()).flush({ missions: MISSIONS, total: 37 });
    await answerMission(2, [{ robot: 'go2_1', event: ContractState.Idle, at: EVENT_AT }]);
    expect(page().querySelectorAll('.event-log .event').length).toBe(1);
  });

  it('should show the duration and the robots of an opened mission', async () => {
    await answerList();

    await click(missionRow(0));
    await answerMission(2, []);

    const lines = [...page().querySelectorAll('.mission-summary li')].map(cellTexts);
    expect(lines).toEqual(['Statut Terminée', 'Durée 2 min 5 s', 'Robots go2_1, go2_2']);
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

    const lines = [...page().querySelectorAll('.distance-list li')].map(cellTexts);
    expect(lines).toEqual(['go2_1 12.4 m', 'go2_2 7.5 m']);
  });

  it('should draw the distance of each robot as a share of the longest one', async () => {
    await answerList();

    await click(missionRow(0));
    await answerMission(2, [], null, DISTANCES);

    const fills = [...page().querySelectorAll<HTMLElement>('.distance-fill')].map((fill) => fill.style.width);
    expect(fills[0]).toBe('100%');
    expect(parseFloat(fills[1])).toBeCloseTo((DISTANCES[SECOND_ROBOT] / DISTANCES[FIRST_ROBOT]) * FULL_PERCENT);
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
    expect(text('.mission-map .message')).toBe('Aucune carte enregistrée pour cette mission.');
  });

  it('should list the objects of interest found during an opened mission', async () => {
    await answerList();

    await click(missionRow(0));
    await answerMission(2, [], null, {}, [
      { id: 'go2_1:hazard:1', category: 'hazard', x: 1.25, y: -2, confidence: 0.9, detectedBy: 'go2_1' },
    ]);

    expect(page().querySelectorAll('.semantic-list li').length).toBe(1);
    expect(text('.semantic-name')).toBe('Extincteur');
    expect(text('.semantic-robots')).toBe('go2_1');
  });

  it('should say so when a mission found no object of interest', async () => {
    await answerList();

    await click(missionRow(0));
    await answerMission(2, []);

    expect(page().querySelector('.semantic-list')).toBeNull();
    expect(page().textContent).toContain("Aucun objet d'intérêt enregistré pour cette mission.");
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
      status: MISSIONS[0].status,
    });
    http.expectOne(`${MISSIONS_URL}/2/map`).error(new ProgressEvent('error'));
    await fixture.whenStable();

    expect(text('.mission-map .message')).toBe(BACKEND_UNREACHABLE_MESSAGE);
    expect(page().querySelectorAll('.event-log .event').length).toBe(1);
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

  it('should show the photos of a patrol under its log, and that it was blocked', async () => {
    await answerList();

    await click(missionRow(0));
    const events = [{ robot: FIRST_ROBOT, event: 'TRAJECTORY_BLOCKED', at: EVENT_AT }];
    http
      .expectOne(`${MISSIONS_URL}/2/logs`)
      .flush({ ...MISSIONS[0], kind: MissionKind.Patrol, events, distances: {} });
    flushMap(2, null);
    // Not stable yet: the photos are asked for once the log, delivered on a later task, says the mission is a patrol.
    await new Promise((resolve) => setTimeout(resolve));
    TestBed.tick();
    const snapshot = { id: 1, missionId: 2, robot: FIRST_ROBOT, checkpoint: 1, checkpointCount: 3, lap: 2, at: EVENT_AT };
    http.expectOne(`${MISSIONS_URL}/2/snapshots`).flush({
      snapshots: [{ ...snapshot, position: { x: 1, y: 2 }, hasImage: true, image: '/api/missions/2/snapshots/1/image' }],
    });
    await fixture.whenStable();

    expect(page().querySelector('.snapshot-image')?.getAttribute('src')).toBe('/api/missions/2/snapshots/1/image');
    expect(text('.snapshot-checkpoint')).toBe('Point 2/3');
    expect(text('.event-state.event-alert')).toBe('TRAJECTOIRE BLOQUÉE');
  });

  it('should not ask for photos when the mission is not a patrol', async () => {
    await answerList();

    await click(missionRow(0));
    await answerMission(2, []);

    expect(page().querySelector('app-patrol-gallery')).toBeNull();
  });

  it('should say so when the events of a mission cannot be fetched', async () => {
    await answerList();

    await click(missionRow(0));
    http.expectOne(`${MISSIONS_URL}/2/logs`).error(new ProgressEvent('error'));
    flushMap(2, null);
    await fixture.whenStable();

    expect(text('.mission-events')).toBe(BACKEND_UNREACHABLE_MESSAGE);
  });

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
    await answer(listUrl(), { missions: [{ ...MISSIONS[0], status: MissionStatus.InProgress }], total: 1 });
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
    http.expectOne(MISSIONS_URL).flush({ message: 'mission en cours' }, { status: 409, statusText: 'Conflict' });
    await fixture.whenStable();

    expect(text('.delete-result')).toBe('Refusé : mission en cours');
  });

  it('should delete nothing when the deletion is cancelled', async () => {
    await answerList();

    await click(findButton('.delete-all'));
    await click(findButton('.delete-tools .secondary-btn'));

    expect(page().querySelector('.delete-tools .confirm-text')).toBeNull();
  });

  function checkbox(index: number): HTMLInputElement {
    return page().querySelectorAll<HTMLInputElement>('.mission .mission-select')[index];
  }

  async function check(box: HTMLInputElement): Promise<void> {
    box.click();
    TestBed.tick();
  }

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
