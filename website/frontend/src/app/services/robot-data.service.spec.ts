import { provideHttpClient } from '@angular/common/http';
import { HttpTestingController, provideHttpClientTesting } from '@angular/common/http/testing';
import { TestBed } from '@angular/core/testing';
import { RobotDataService } from './robot-data.service';
import { ApiEndpoint } from '@app/constants/const/api.const';
import { RobotStatus } from '@app/constants/types/robot-status.type';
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
      { id: 'go2', state: 'IDLE', battery: REPORTED_BATTERY },
      { id: 'go2_2', state: 'OFFLINE', battery: null },
    ]);

    expect(service.all().map((robot) => [robot.id, robot.status, robot.battery])).toEqual([
      ['go2', RobotStatus.Online, SHOWN_BATTERY],
      ['go2_2', RobotStatus.Offline, 0],
    ]);
  });

  it('should apply the state a robot reports', () => {
    answerRobots([{ id: 'go2', state: 'IDLE', battery: null }]);

    service.setStatus('go2', RobotStatus.Mission);
    expect(service.getById('go2')?.status).toBe(RobotStatus.Mission);
  });

  it('should ignore a robot it does not know', () => {
    answerRobots([{ id: 'go2', state: 'IDLE', battery: null }]);

    service.setStatus('not-a-robot', RobotStatus.Mission);
    expect(service.all().map((robot) => robot.id)).toEqual(['go2']);
  });

  it('should show no robots when the backend is unreachable', () => {
    http.expectOne(`${environment.apiUrl}${ApiEndpoint.Robots}`).error(new ProgressEvent('error'));

    expect(service.all()).toEqual([]);
  });
});
