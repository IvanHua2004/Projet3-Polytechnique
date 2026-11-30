/* eslint-disable @typescript-eslint/no-magic-numbers */
import { provideHttpClient } from '@angular/common/http';
import { HttpTestingController, provideHttpClientTesting } from '@angular/common/http/testing';
import { TestBed } from '@angular/core/testing';
import { RobotDataService } from './robot-data.service';
import { ApiEndpoint } from '@app/constants/const/api.const';
import { ContractState } from '@app/constants/types/contract-state.type';
import { RobotStatus } from '@app/constants/types/robot-status.type';
import { Slope } from '@app/constants/types/slope.type';
import { environment } from '@environments/environment';

const REPORTED_BATTERY = 87.6;
const SHOWN_BATTERY = 88;

describe('RobotDataService', () => {
  let service: RobotDataService;
  let http: HttpTestingController;

  beforeEach(() => {
    TestBed.configureTestingModule({
      providers: [provideHttpClient(), provideHttpClientTesting()],
    });
    service = TestBed.inject(RobotDataService);
    http = TestBed.inject(HttpTestingController);
  });

  afterEach(() => http.verify());

  function answerRobots(robots: unknown[]): void {
    http.expectOne(`${environment.apiUrl}${ApiEndpoint.Robots}`).flush({ robots });
  }

  it('should list the robots the backend reports', () => {
    answerRobots([
      { id: 'go2_1', state: ContractState.Idle, battery: REPORTED_BATTERY },
      { id: 'go2_2', state: ContractState.Offline, battery: null },
    ]);

    expect(service.all().map((robot) => [robot.id, robot.status, robot.battery])).toEqual([
      ['go2_1', RobotStatus.Online, SHOWN_BATTERY],
      ['go2_2', RobotStatus.Offline, 0],
    ]);
  });

  it('should apply the state a robot reports', () => {
    answerRobots([{ id: 'go2_1', state: ContractState.Idle, battery: null }]);

    service.setStatus('go2_1', RobotStatus.Mission);
    expect(service.getById('go2_1')?.status).toBe(RobotStatus.Mission);
  });

  it('should update the battery level dynamically', () => {
    answerRobots([{ id: 'go2', state: ContractState.Idle, battery: 80 }]);

    service.setBattery('go2', 74.6);
    expect(service.getById('go2')?.battery).toBe(75);
    service.setBattery('go2', null);
    expect(service.getById('go2')?.battery).toBe(0);
  });

  it('should follow the slope each robot is crossing', () => {
    answerRobots([{ id: 'go2_1', state: ContractState.Navigating, battery: 80 }]);
    expect(service.getById('go2_1')?.slope).toBe(Slope.Flat);

    service.setSlope('go2_1', Slope.Up);
    expect(service.getById('go2_1')?.slope).toBe(Slope.Up);
    service.setPositions([{ id: 'go2_1', x: 50, y: 0, yaw: 0, slope: Slope.Down }]);
    expect(service.getById('go2_1')?.slope).toBe(Slope.Down);
    service.setPositions([{ id: 'go2_1', x: 50, y: 0, yaw: 0 }]);
    expect(service.getById('go2_1')?.slope).toBe(Slope.Down);
  });

  it('should ignore a robot it does not know', () => {
    answerRobots([{ id: 'go2_1', state: ContractState.Idle, battery: null }]);

    service.setStatus('not-a-robot', RobotStatus.Mission);
    expect(service.all().map((robot) => robot.id)).toEqual(['go2_1']);
  });

  it('should report a STARTING robot as starting its mission', () => {
    answerRobots([{ id: 'go2_1', state: ContractState.Starting, battery: null }]);

    expect(service.getById('go2_1')?.status).toBe(RobotStatus.Starting);
    expect(service.missionInProgress()).toBe(true);
  });

  it('should report an IDENTIFYING robot as identifying', () => {
    answerRobots([{ id: 'go2_1', state: ContractState.Identifying, battery: null }]);

    expect(service.getById('go2_1')?.status).toBe(RobotStatus.Identifying);
  });

  it('should report a RETURNING robot as returning without blocking a new mission', () => {
    answerRobots([
      { id: 'go2_1', state: ContractState.Returning, battery: null },
      { id: 'go2_2', state: ContractState.Idle, battery: null },
    ]);

    expect(service.getById('go2_1')?.status).toBe(RobotStatus.Returning);
    expect(service.missionInProgress()).toBe(false);
    expect(service.isSelectable(service.all()[0])).toBe(false);
    expect(service.isSelectable(service.all()[1])).toBe(true);
  });

  it('should expose the robot distance to home', () => {
    answerRobots([{ id: 'go2_1', state: ContractState.Idle, battery: null, distanceToHome: 0.75 }]);

    expect(service.getById('go2_1')?.distanceToHome).toBe(0.75);
  });

  it('should let no robot be selected while a mission is starting or running', () => {
    answerRobots([
      { id: 'go2_1', state: ContractState.Idle, battery: null },
      { id: 'go2_2', state: ContractState.Idle, battery: null },
    ]);
    const idleRobot = service.all()[1];
    expect(service.isSelectable(idleRobot)).toBe(true);

    for (const status of [RobotStatus.Starting, RobotStatus.Mission]) {
      service.setStatus('go2_1', status);
      service.toggleSelect(idleRobot);
      expect(service.isSelectable(idleRobot)).toBe(false);
      expect(service.selectedCount()).toBe(0);
    }

    service.setStatus('go2_1', RobotStatus.Online);
    expect(service.isSelectable(idleRobot)).toBe(true);
  });

  it('should drop from the selection a robot that starts following a trajectory', () => {
    answerRobots([
      { id: 'go2_1', state: ContractState.Idle, battery: null },
      { id: 'go2_2', state: ContractState.Idle, battery: null },
    ]);
    service.toggleSelect(service.all()[0]);
    service.toggleSelect(service.all()[1]);

    service.setTraveling('go2_1', true);
    service.setStatus('go2_1', RobotStatus.Mission);

    expect(service.selectedIdList()).toEqual(['go2_2']);
    expect(service.isSelectable(service.all()[0])).toBe(false);
    expect(service.missionInProgress()).toBe(false);
  });

  it('should drop from the selection a robot that goes offline', () => {
    answerRobots([{ id: 'go2_1', state: ContractState.Idle, battery: null }]);
    service.toggleSelect(service.all()[0]);

    service.setStatus('go2_1', RobotStatus.Offline);

    expect(service.selectedCount()).toBe(0);
  });

  it('should place each robot at the position it reports and forget a robot that stops reporting one', () => {
    answerRobots([
      { id: 'go2_1', state: ContractState.Idle, battery: REPORTED_BATTERY },
      { id: 'go2_2', state: ContractState.Idle, battery: REPORTED_BATTERY },
    ]);

    service.setPositions([{ id: 'go2_2', x: 2.5, y: -1, yaw: 0 }]);

    expect(service.getById('go2_1')?.position).toBeNull();
    expect(service.getById('go2_2')?.position).toEqual({ id: 'go2_2', x: 2.5, y: -1, yaw: 0 });

    service.setPositions([]);

    expect(service.getById('go2_2')?.position).toBeNull();
  });

  it('should show no robots and report the failure when the backend is unreachable', () => {
    http.expectOne(`${environment.apiUrl}${ApiEndpoint.Robots}`).error(new ProgressEvent('error'));

    expect(service.all()).toEqual([]);
    expect(service.loadFailed()).toBe(true);
  });

  it('should clear the failure once a retry reaches the backend', () => {
    http.expectOne(`${environment.apiUrl}${ApiEndpoint.Robots}`).error(new ProgressEvent('error'));

    service.reload();
    answerRobots([{ id: 'go2_1', state: ContractState.Idle, battery: null }]);

    expect(service.loadFailed()).toBe(false);
    expect(service.all().map((robot) => robot.id)).toEqual(['go2_1']);
  });

  it('should report an ERROR robot as in error', () => {
    answerRobots([{ id: 'go2_1', state: ContractState.Error, battery: null }]);

    expect(service.getById('go2_1')?.status).toBe(RobotStatus.Maintenance);
  });
});
