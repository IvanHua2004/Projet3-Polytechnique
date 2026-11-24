import { provideHttpClient } from '@angular/common/http';
import { HttpTestingController, provideHttpClientTesting } from '@angular/common/http/testing';
import { TestBed } from '@angular/core/testing';
import { TrajectoryService } from './trajectory.service';
import { TrajectoryStatus, TrajectoryUpdate } from '@app/constants/interfaces/trajectory.interface';
import { RobotStat } from '@app/constants/interfaces/robot-stat.interface';
import { ApiEndpoint } from '@app/constants/const/api.const';
import { ContractState } from '@app/constants/types/contract-state.type';
import { RobotStatus } from '@app/constants/types/robot-status.type';
import { RobotDataService } from '@app/services/robot-data.service';
import { environment } from '@environments/environment';

const URL = `${environment.apiUrl}/robots/go2_1/trajectory`;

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
  };
}

describe('TrajectoryService', () => {
  let service: TrajectoryService;
  let http: HttpTestingController;
  let robotData: RobotDataService;

  beforeEach(() => {
    TestBed.configureTestingModule({
      providers: [provideHttpClient(), provideHttpClientTesting()],
    });
    service = TestBed.inject(TrajectoryService);
    robotData = TestBed.inject(RobotDataService);
    http = TestBed.inject(HttpTestingController);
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

  it('should send every robot its own draft at once', () => {
    service.selectRobot('go2_1');
    service.addWaypoint({ x: 1, y: 2 });
    service.selectRobot('go2_2');
    service.addWaypoint({ x: 3, y: 4 });
    expect(service.sendable()).toEqual(['go2_1', 'go2_2']);

    service.sendAll();

    const first = http.expectOne(URL);
    const second = http.expectOne(`${environment.apiUrl}/robots/go2_2/trajectory`);
    expect(first.request.body).toEqual({ waypoints: [{ x: 1, y: 2 }] });
    expect(second.request.body).toEqual({ waypoints: [{ x: 3, y: 4 }] });
    first.flush({ accepted: true });
    second.flush({ message: 'The robot is busy' }, { status: 409, statusText: 'Conflict' });

    expect(service.results().map((result) => result.ok)).toEqual([true, false]);
    expect(service.drafts()).toEqual(new Map([['go2_2', [{ x: 3, y: 4 }]]]));
  });

  it('should not send a draft to a robot that cannot receive it', () => {
    service.selectRobot('go2_1');
    service.addWaypoint({ x: 1, y: 2 });
    service.selectRobot('go2_2');
    service.addWaypoint({ x: 3, y: 4 });
    robotData.setStatus('go2_2', RobotStatus.Offline);

    expect(service.sendable()).toEqual(['go2_1']);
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

  it('should not let a robot receive a trajectory while another robot is in mission', () => {
    robotData.setStatus('go2_2', RobotStatus.Mission);

    expect(service.canReceive({ id: 'go2_1', status: RobotStatus.Online } as RobotStat)).toBe(
      false,
    );
  });

  it('should keep a blocked robot from being sent again until the others are done', () => {
    service.update(update(TrajectoryStatus.Running));
    robotData.setStatus('go2_2', RobotStatus.Mission);
    service.update(update(TrajectoryStatus.Blocked, 1));
    service.selectRobot('go2_1');
    service.addWaypoint({ x: 1, y: 2 });

    service.send();
    http.expectNone(URL);

    robotData.setStatus('go2_2', RobotStatus.Online);
    service.send();
    http.expectOne(URL).flush({ accepted: true });
  });

  it('should stop the robot when its trajectory is cancelled', () => {
    service.cancel('go2_1');

    const request = http.expectOne(URL);
    expect(request.request.method).toBe('DELETE');
    request.flush({ accepted: true });
  });

  it('should cancel the running trajectory and the draft when planning is quit', () => {
    service.setPlanning(true);
    service.selectRobot('go2_1');
    service.addWaypoint({ x: 1, y: 1 });
    service.update(update(TrajectoryStatus.Running));

    service.quitPlanning();

    expect(service.planning()).toBe(false);
    expect(service.draft()).toEqual([]);
    const request = http.expectOne(URL);
    expect(request.request.method).toBe('DELETE');
    request.flush({ accepted: true });
  });

  it('should not stop a robot that is not following a trajectory when planning is quit', () => {
    service.setPlanning(true);
    service.update(update(TrajectoryStatus.Blocked));

    service.quitPlanning();

    http.expectNone(URL);
  });
});
