/* eslint-disable @typescript-eslint/no-magic-numbers */
import { provideHttpClient } from '@angular/common/http';
import { HttpTestingController, provideHttpClientTesting } from '@angular/common/http/testing';
import { TestBed } from '@angular/core/testing';
import { SafetyAlertService } from './safety-alert.service';
import { ApiEndpoint } from '@app/constants/const/api.const';
import { ALERT_CATCH_UP_LIMIT, ALERT_CATCH_UP_MS } from '@app/constants/const/safety-alert.const';
import { SafetyAlert } from '@app/constants/interfaces/safety-alert.interface';
import { SafetyCause } from '@app/constants/types/safety-cause.type';
import { environment } from '@environments/environment';

const URL = `${environment.apiUrl}${ApiEndpoint.Alerts}?limit=${ALERT_CATCH_UP_LIMIT}`;

function alert(id: number, at = new Date().toISOString()): SafetyAlert {
  return {
    id,
    robot: 'go2_1',
    cause: SafetyCause.Cliff,
    at,
    distance: 0.83,
    position: { x: 68.77, y: -0.2 },
  };
}

describe('SafetyAlertService', () => {
  let service: SafetyAlertService;
  let http: HttpTestingController;

  beforeEach(() => {
    TestBed.configureTestingModule({
      providers: [provideHttpClient(), provideHttpClientTesting()],
    });
    service = TestBed.inject(SafetyAlertService);
    http = TestBed.inject(HttpTestingController);
  });

  afterEach(() => http.verify());

  function ids(): number[] {
    return service.active().map((shown) => shown.id);
  }

  it('should show an alert as soon as it is raised, the most recent first', () => {
    http.expectOne(URL).flush({ alerts: [], total: 0 });

    service.raise(alert(1));
    service.raise(alert(2));

    expect(ids()).toEqual([2, 1]);
  });

  it('should keep an alert until it is dismissed, and only that one', () => {
    http.expectOne(URL).flush({ alerts: [], total: 0 });
    service.raise(alert(1));
    service.raise(alert(2));

    service.dismiss(2);

    expect(ids()).toEqual([1]);
  });

  it('should fetch the alerts raised before it was listening', () => {
    http.expectOne(URL).flush({ alerts: [alert(4), alert(3)], total: 4 });

    expect(ids()).toEqual([4, 3]);
  });

  it('should leave out an alert too old to be news', () => {
    const old = new Date(Date.now() - ALERT_CATCH_UP_MS - 60_000).toISOString();

    http.expectOne(URL).flush({ alerts: [alert(4), alert(3, old)], total: 4 });

    expect(ids()).toEqual([4]);
  });

  it('should not bring back a dismissed alert, nor show one twice, when it catches up again', () => {
    http.expectOne(URL).flush({ alerts: [alert(2), alert(1)], total: 2 });
    service.dismiss(1);
    service.raise(alert(2));

    service.catchUp();
    http.expectOne(URL).flush({ alerts: [alert(3), alert(2), alert(1)], total: 3 });

    expect(ids()).toEqual([3, 2]);
  });

  it('should show nothing, and not fail, when the backend does not answer', () => {
    http.expectOne(URL).error(new ProgressEvent('error'));

    expect(ids()).toEqual([]);
  });
});
