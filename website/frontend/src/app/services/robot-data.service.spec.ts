import { TestBed } from '@angular/core/testing';
import { RobotDataService } from './robot-data.service';

describe('RobotDataService', () => {
  let service: RobotDataService;

  beforeEach(() => {
    TestBed.configureTestingModule({});
    service = TestBed.inject(RobotDataService);
  });

  it('should apply the state a robot reports', () => {
    service.setStatus('go2', 'mission');
    expect(service.all().find((robot) => robot.id === 'go2')?.status).toBe('mission');

    service.setStatus('go2', 'online');
    expect(service.all().find((robot) => robot.id === 'go2')?.status).toBe('online');
  });

  it('should ignore a robot it does not know', () => {
    const before = service.all();
    service.setStatus('not-a-robot', 'mission');
    expect(service.all().map((robot) => robot.status)).toEqual(before.map((robot) => robot.status));
  });
});
