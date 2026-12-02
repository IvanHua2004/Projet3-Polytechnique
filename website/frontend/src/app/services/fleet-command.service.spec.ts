/* eslint-disable @typescript-eslint/no-magic-numbers */
import { provideHttpClient } from '@angular/common/http';
import { HttpTestingController, provideHttpClientTesting } from '@angular/common/http/testing';
import { TestBed } from '@angular/core/testing';
import { FleetCommandService } from './fleet-command.service';
import { ApiEndpoint } from '@app/constants/const/api.const';
import { environment } from '@environments/environment';

describe('FleetCommandService', () => {
  let service: FleetCommandService;
  let http: HttpTestingController;

  beforeEach(() => {
    TestBed.configureTestingModule({
      providers: [provideHttpClient(), provideHttpClientTesting()],
    });
    service = TestBed.inject(FleetCommandService);
    http = TestBed.inject(HttpTestingController);
  });

  afterEach(() => http.verify());

  it('should start a mission with the given robots', () => {
    service.startMission(['go2_1', 'go2_2']).subscribe();
    const request = http.expectOne(`${environment.apiUrl}${ApiEndpoint.MissionStart}`);
    expect(request.request.method).toBe('POST');
    expect(request.request.body).toEqual({ robots: ['go2_1', 'go2_2'] });
  });

  it('should stop a mission for the given robots', () => {
    service.stopMission(['go2_1']).subscribe();
    const request = http.expectOne(`${environment.apiUrl}${ApiEndpoint.MissionStop}`);
    expect(request.request.method).toBe('POST');
    expect(request.request.body).toEqual({ robots: ['go2_1'] });
  });

  it('should send the fleet home', () => {
    service.returnHome().subscribe();
    const request = http.expectOne(`${environment.apiUrl}${ApiEndpoint.MissionReturnHome}`);
    expect(request.request.method).toBe('POST');
  });

  it('should ask one robot to identify itself', () => {
    service.identify('go2_2').subscribe();
    const request = http.expectOne(`${environment.apiUrl}${ApiEndpoint.Robots}/go2_2/identify`);
    expect(request.request.method).toBe('POST');
  });

  it('should read and write the battery threshold', () => {
    const url = `${environment.apiUrl}${ApiEndpoint.BatteryThreshold}`;
    let read = 0;
    service.getBatteryThreshold().subscribe((response) => (read = response.threshold));
    http.expectOne(url).flush({ threshold: 40 });
    expect(read).toBe(40);

    service.setBatteryThreshold(25).subscribe();
    const request = http.expectOne(url);
    expect(request.request.method).toBe('PUT');
    expect(request.request.body).toEqual({ threshold: 25 });
  });
});
