import { provideHttpClient } from '@angular/common/http';
import { HttpTestingController, provideHttpClientTesting } from '@angular/common/http/testing';
import { TestBed } from '@angular/core/testing';
import { TrajectoryService } from './trajectory.service';
import {
  CandidatePath,
  TrajectoryMode,
  TrajectoryStatus,
  TrajectoryUpdate,
} from '@app/constants/interfaces/trajectory.interface';
import { RobotStat } from '@app/constants/interfaces/robot-stat.interface';
import { ApiEndpoint } from '@app/constants/const/api.const';
import { UNEXPLORED_WAYPOINT_MESSAGE } from '@app/constants/const/trajectory.const';
import { ContractState } from '@app/constants/types/contract-state.type';
import { RobotStatus } from '@app/constants/types/robot-status.type';
import { MapDataService } from '@app/services/map-data.service';
import { RobotDataService } from '@app/services/robot-data.service';
import { environment } from '@environments/environment';

const URL = `${environment.apiUrl}/robots/go2_1/trajectory`;
const PATHS_URL = `${environment.apiUrl}/robots/go2_1/paths`;

const CANDIDATES: CandidatePath[] = [
  { id: 'path-1', length: 4, waypoints: [{ x: 4, y: 0 }] },
  {
    id: 'path-2',
    length: 6,
    waypoints: [
      { x: 2, y: 2 },
      { x: 4, y: 0 },
    ],
  },
  {
    id: 'path-3',
    length: 7,
    waypoints: [
      { x: 2, y: -2 },
      { x: 4, y: 0 },
    ],
  },
];

function update(status: TrajectoryStatus, waypointIndex = 0): TrajectoryUpdate {
  return {
    id: 'go2_1',
    status,
    waypointIndex,
    waypointCount: 2,
    waypoints: [
      { x: 1, y: 2 },
      { x: 3, y: 4 },
    ],
    message: '',
    patrol: false,
    lap: 0,
    mode: TrajectoryMode.Waypoints,
  };
}

describe('TrajectoryService', () => {
  let service: TrajectoryService;
  let http: HttpTestingController;
  let robotData: RobotDataService;
  let mapData: MapDataService;

  beforeEach(() => {
    TestBed.configureTestingModule({
      providers: [provideHttpClient(), provideHttpClientTesting()],
    });
    service = TestBed.inject(TrajectoryService);
    robotData = TestBed.inject(RobotDataService);
    http = TestBed.inject(HttpTestingController);
    mapData = TestBed.inject(MapDataService);
    vi.spyOn(mapData, 'isExplored').mockReturnValue(true);
    http.expectOne(`${environment.apiUrl}${ApiEndpoint.Robots}`).flush({
      robots: [
        { id: 'go2_1', state: ContractState.Idle, battery: null },
        { id: 'go2_2', state: ContractState.Idle, battery: null },
      ],
    });
  });

  afterEach(() => http.verify());

  it('should ignore waypoints until a robot is chosen', () => {
    service.addWaypoint({ x: 1, y: 1 });
    expect(service.draft()).toEqual([]);
  });

  it('should refuse a waypoint in an unexplored zone', () => {
    vi.spyOn(mapData, 'isExplored').mockReturnValue(false);
    service.selectRobot('go2_1');
    service.addWaypoint({ x: 1, y: 2 });

    expect(service.draft()).toEqual([]);
    expect(service.results()).toEqual([{ ok: false, message: UNEXPLORED_WAYPOINT_MESSAGE }]);
  });

  it('should send the waypoints in the order they were placed to the chosen robot', () => {
    service.selectRobot('go2_1');
    service.addWaypoint({ x: 1, y: 2 });
    service.addWaypoint({ x: 3, y: 4 });
    service.send();

    const request = http.expectOne(URL);
    expect(request.request.method).toBe('POST');
    expect(request.request.body).toEqual({
      waypoints: [
        { x: 1, y: 2 },
        { x: 3, y: 4 },
      ],
      mode: TrajectoryMode.Waypoints,
    });
    request.flush({ id: 'go2_1', accepted: true, message: 'Following 2 waypoint(s)' });

    expect(service.results().map((result) => result.ok)).toEqual([true]);
    expect(service.draft()).toEqual([]);
  });

  it('should keep the draft and report the reason when the robot refuses', () => {
    service.selectRobot('go2_1');
    service.addWaypoint({ x: 1, y: 2 });
    service.send();

    http
      .expectOne(URL)
      .flush({ message: 'The robot is busy' }, { status: 409, statusText: 'Conflict' });

    expect(service.results()).toEqual([
      { ok: false, message: 'go2_1 : Refusé : The robot is busy' },
    ]);
    expect(service.draft()).toEqual([{ x: 1, y: 2 }]);
  });

  it('should keep the draft of each robot while switching between them', () => {
    service.selectRobot('go2_1');
    service.addWaypoint({ x: 1, y: 2 });
    service.selectRobot('go2_2');
    service.addWaypoint({ x: 3, y: 4 });

    expect(service.draft()).toEqual([{ x: 3, y: 4 }]);
    service.selectRobot('go2_1');
    expect(service.draft()).toEqual([{ x: 1, y: 2 }]);
  });

  it('should not send a draft to a robot that cannot receive it', () => {
    service.selectRobot('go2_1');
    service.addWaypoint({ x: 1, y: 2 });
    robotData.setStatus('go2_1', RobotStatus.Offline);

    service.send();

    http.expectNone(URL);
  });

  it('should raise an alert when a trajectory is blocked and clear it once the robot moves again', () => {
    service.update(update(TrajectoryStatus.Running));
    expect(service.alerts()).toEqual([]);

    service.update(update(TrajectoryStatus.Blocked, 1));
    expect(service.alerts().map((alert) => alert.waypointIndex)).toEqual([1]);

    service.update(update(TrajectoryStatus.Running));
    expect(service.alerts()).toEqual([]);
  });

  it('should clear the blocked robot and open an empty draft for it when asked to replan', () => {
    service.selectRobot('go2_2');
    service.addWaypoint({ x: 5, y: 5 });
    service.update(update(TrajectoryStatus.Blocked, 1));

    service.replan('go2_1');

    expect(service.planning()).toBe(true);
    expect(service.plannedRobotId()).toBe('go2_1');
    expect(service.draft()).toEqual([]);
    const request = http.expectOne(URL);
    expect(request.request.method).toBe('DELETE');
    request.flush({ accepted: true });
    expect(service.alerts().length).toBe(1);

    service.update(update(TrajectoryStatus.Idle));
    expect(service.alerts()).toEqual([]);
    expect(service.shownOnMap()).toEqual([]);
  });

  it('should only show running and blocked trajectories on the map', () => {
    service.update(update(TrajectoryStatus.Succeeded));
    expect(service.shownOnMap()).toEqual([]);

    service.update(update(TrajectoryStatus.Blocked));
    expect(service.shownOnMap().length).toBe(1);
  });

  it('should only let an online robot that follows no trajectory receive one', () => {
    const robot = { id: 'go2_1', status: RobotStatus.Online } as RobotStat;

    expect(service.canReceive(undefined)).toBe(false);
    expect(service.canReceive({ ...robot, status: RobotStatus.Mission })).toBe(false);
    expect(service.canReceive(robot)).toBe(true);

    service.update(update(TrajectoryStatus.Running));
    expect(service.canReceive(robot)).toBe(false);
  });

  it('should let the idle robot receive a trajectory while the other one is in mission', () => {
    robotData.setStatus('go2_2', RobotStatus.Mission);
    service.selectRobot('go2_1');
    service.addWaypoint({ x: 1, y: 2 });

    service.send();

    http.expectOne(URL).flush({ accepted: true });
  });

  it('should let no robot receive a trajectory while both are in mission', () => {
    robotData.setStatus('go2_1', RobotStatus.Mission);
    robotData.setStatus('go2_2', RobotStatus.Mission);
    service.selectRobot('go2_1');
    service.addWaypoint({ x: 1, y: 2 });

    service.send();

    http.expectNone(URL);
  });

  it('should show a robot following its trajectory as moving, not in mission', () => {
    robotData.setStatus('go2_1', RobotStatus.Mission);
    service.update(update(TrajectoryStatus.Running));

    expect(robotData.getById('go2_1')?.status).toBe(RobotStatus.Moving);
    expect(service.inMission(robotData.getById('go2_1'))).toBe(false);
    expect(robotData.missionInProgress()).toBe(false);

    service.update(update(TrajectoryStatus.Succeeded));
    expect(robotData.getById('go2_1')?.status).toBe(RobotStatus.Mission);
  });

  it('should show a patrolling robot as in mission', () => {
    robotData.setStatus('go2_1', RobotStatus.Mission);
    service.update({ ...update(TrajectoryStatus.Running), patrol: true, lap: 1 });

    expect(robotData.getById('go2_1')?.status).toBe(RobotStatus.Mission);
    expect(robotData.missionInProgress()).toBe(true);
  });

  it('should stop the robot when its trajectory is cancelled', () => {
    service.cancel('go2_1');

    const request = http.expectOne(URL);
    expect(request.request.method).toBe('DELETE');
    request.flush({ accepted: true });
  });

  it('should only close the planner, keeping the robots moving and the drafts', () => {
    service.setPlanning(true);
    service.selectRobot('go2_1');
    service.addWaypoint({ x: 1, y: 1 });

    service.setPlanning(false);

    expect(service.planning()).toBe(false);
    expect(service.draft()).toEqual([{ x: 1, y: 1 }]);
    http.expectNone(URL);
  });

  it('should ask the backend for the candidate paths to the chosen destination', () => {
    service.selectRobot('go2_1');
    service.setMode(TrajectoryMode.Destination);
    service.chooseDestination({ x: 4, y: 0 });
    expect(service.computing()).toBe(true);

    const request = http.expectOne((candidate) => candidate.url === PATHS_URL);
    expect(request.request.method).toBe('GET');
    expect(request.request.params.get('x')).toBe('4');
    expect(request.request.params.get('y')).toBe('0');
    request.flush({ id: 'go2_1', destination: { x: 4, y: 0 }, paths: CANDIDATES });

    expect(service.computing()).toBe(false);
    expect(service.candidates().length).toBe(CANDIDATES.length);
    expect(service.chosenPath()).toBeUndefined();
  });

  it('should send only the path the operator clicked on', () => {
    service.selectRobot('go2_1');
    service.setMode(TrajectoryMode.Destination);
    service.chooseDestination({ x: 4, y: 0 });
    http
      .expectOne((candidate) => candidate.url === PATHS_URL)
      .flush({ id: 'go2_1', destination: { x: 4, y: 0 }, paths: CANDIDATES });

    service.choosePath('path-2');
    service.send();

    const request = http.expectOne(URL);
    expect(request.request.body).toEqual({
      waypoints: CANDIDATES[1].waypoints,
      mode: TrajectoryMode.Destination,
    });
    request.flush({ accepted: true });
    expect(service.candidates()).toEqual([]);
    expect(service.destination()).toBeNull();
  });

  it('should not send anything before a path is chosen', () => {
    service.selectRobot('go2_1');
    service.setMode(TrajectoryMode.Destination);
    service.chooseDestination({ x: 4, y: 0 });
    http
      .expectOne((candidate) => candidate.url === PATHS_URL)
      .flush({ id: 'go2_1', destination: { x: 4, y: 0 }, paths: CANDIDATES });

    service.send();

    http.expectNone(URL);
  });

  it('should report why no path could be computed', () => {
    service.selectRobot('go2_1');
    service.setMode(TrajectoryMode.Destination);
    service.chooseDestination({ x: 4, y: 0 });

    http
      .expectOne((candidate) => candidate.url === PATHS_URL)
      .flush({ message: 'Hors carte' }, { status: 409, statusText: 'Conflict' });

    expect(service.results()).toEqual([{ ok: false, message: 'go2_1 : Refusé : Hors carte' }]);
    expect(service.candidates()).toEqual([]);
  });

  it('should keep the candidates of each robot while switching between them', () => {
    service.selectRobot('go2_1');
    service.setMode(TrajectoryMode.Destination);
    service.chooseDestination({ x: 4, y: 0 });
    http
      .expectOne((candidate) => candidate.url === PATHS_URL)
      .flush({ id: 'go2_1', destination: { x: 4, y: 0 }, paths: CANDIDATES });
    service.choosePath('path-2');

    service.selectRobot('go2_2');
    expect(service.candidates()).toEqual([]);

    service.selectRobot('go2_1');
    expect(service.chosenPath()).toEqual(CANDIDATES[1]);
  });

  it('should reopen the destination mode to replan a robot blocked on its way to a destination', () => {
    service.update({ ...update(TrajectoryStatus.Blocked, 1), mode: TrajectoryMode.Destination });

    service.replan('go2_1');

    expect(service.mode()).toBe(TrajectoryMode.Destination);
    http.expectOne(URL).flush({ accepted: true });
  });

  it('should keep the trajectory type chosen for each robot', () => {
    service.selectRobot('go2_2');
    service.setMode(TrajectoryMode.Destination);
    service.selectRobot('go2_1');
    expect(service.mode()).toBe(TrajectoryMode.Waypoints);
    service.addWaypoint({ x: 1, y: 2 });

    service.send();

    expect(http.expectOne(URL).request.body.mode).toBe(TrajectoryMode.Waypoints);
    service.selectRobot('go2_2');
    expect(service.mode()).toBe(TrajectoryMode.Destination);
  });

  it('should open the tab of a robot on the type of the trajectory it follows', () => {
    service.update({ ...update(TrajectoryStatus.Running), mode: TrajectoryMode.Destination });
    service.selectRobot('go2_1');

    expect(service.mode()).toBe(TrajectoryMode.Destination);
    expect(service.canReceive(robotData.getById('go2_1'))).toBe(false);
  });

  it('should keep the robot locked while its trajectory is being sent', () => {
    service.selectRobot('go2_1');
    service.addWaypoint({ x: 1, y: 2 });

    service.send();
    expect(service.sending()).toBe(true);
    expect(service.canReceive(robotData.getById('go2_1'))).toBe(false);
    service.send();

    http.expectOne(URL).flush({ message: 'busy' }, { status: 409, statusText: 'Conflict' });
    expect(service.sending()).toBe(false);
    expect(service.draft()).toEqual([{ x: 1, y: 2 }]);
  });
});
