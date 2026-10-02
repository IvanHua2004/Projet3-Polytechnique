import { TestBed } from '@angular/core/testing';
import { RobotDataService } from './robot-data.service';
import { RobotStatus } from '@app/constants/types/robot-status.type';

describe('RobotDataService', () => {
  let service: RobotDataService;

  beforeEach(() => {
    TestBed.configureTestingModule({});
    service = TestBed.inject(RobotDataService);
  });

  it('should apply the state a robot reports', () => {
    service.setStatus('go2', RobotStatus.Mission);
    expect(service.all().find((robot) => robot.id === 'go2')?.status).toBe(RobotStatus.Mission);

    service.setStatus('go2', RobotStatus.Online);
    expect(service.all().find((robot) => robot.id === 'go2')?.status).toBe(RobotStatus.Online);
  });

  it('should ignore a robot it does not know', () => {
    const before = service.all();
    service.setStatus('not-a-robot', RobotStatus.Mission);
    expect(service.all().map((robot) => robot.status)).toEqual(before.map((robot) => robot.status));
  });
});
