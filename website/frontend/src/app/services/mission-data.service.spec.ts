import { provideHttpClient } from '@angular/common/http';
import { HttpTestingController, provideHttpClientTesting } from '@angular/common/http/testing';
import { TestBed } from '@angular/core/testing';
import { MissionDataService } from './mission-data.service';
import { RobotDataService } from './robot-data.service';
import { ApiEndpoint } from '@app/constants/const/api.const';
import { ContractState } from '@app/constants/types/contract-state.type';
import { MissionStatus } from '@app/constants/types/mission-status.type';
import { RobotStatus } from '@app/constants/types/robot-status.type';
import { environment } from '@environments/environment';

describe('MissionDataService', () => {
  let service: MissionDataService;
  let robotData: RobotDataService;

  beforeEach(() => {
    TestBed.configureTestingModule({
      providers: [provideHttpClient(), provideHttpClientTesting()],
    });
    robotData = TestBed.inject(RobotDataService);
    TestBed.inject(HttpTestingController)
      .expectOne(`${environment.apiUrl}${ApiEndpoint.Robots}`)
      .flush({ robots: [{ id: 'go2_1', state: ContractState.Idle, battery: null }] });
    service = TestBed.inject(MissionDataService);
  });

  function statuses(): MissionStatus[] {
    return service.all().map((mission) => mission.status);
  }

  it('should list no mission before one is launched', () => {
    expect(service.all()).toEqual([]);
  });

  it('should follow a mission from its start to its stop', () => {
    service.start(['go2_1']);
    expect(statuses()).toEqual([MissionStatus.Starting]);

    service.markRunning();
    expect(statuses()).toEqual([MissionStatus.InProgress]);

    service.end(MissionStatus.Finished);
    expect(statuses()).toEqual([MissionStatus.Finished]);
  });

  it('should mark a refused mission as failed and leave earlier missions alone', () => {
    service.start(['go2_1']);
    service.end(MissionStatus.Finished);
    service.start(['go2_1']);
    service.end(MissionStatus.Failed);

    expect(statuses()).toEqual([MissionStatus.Finished, MissionStatus.Failed]);
  });

  it('should end the mission when its robots leave their mission states', () => {
    service.start(['go2_1']);
    service.markRunning();

    robotData.setStatus('go2_1', RobotStatus.Mission);
    TestBed.tick();
    expect(statuses()).toEqual([MissionStatus.InProgress]);

    robotData.setStatus('go2_1', RobotStatus.Online);
    TestBed.tick();
    expect(statuses()).toEqual([MissionStatus.Finished]);
  });
});
