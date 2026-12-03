import { provideHttpClient } from '@angular/common/http';
import { HttpTestingController, provideHttpClientTesting } from '@angular/common/http/testing';
import { signal } from '@angular/core';
import { ComponentFixture, TestBed } from '@angular/core/testing';
import { provideRouter } from '@angular/router';
import { ApiEndpoint } from '@app/constants/const/api.const';
import { ALERT_CATCH_UP_LIMIT, SAFETY_CAUSE_LABEL } from '@app/constants/const/safety-alert.const';
import { SafetyAlert } from '@app/constants/interfaces/safety-alert.interface';
import { SafetyCause } from '@app/constants/types/safety-cause.type';
import { RobotSocketService } from '@app/services/robot-socket.service';
import { SafetyAlertService } from '@app/services/safety-alert.service';
import { environment } from '@environments/environment';
import { DashboardHeader } from './dashboard-header';

const CLIFF: SafetyAlert = {
  id: 7,
  robot: 'go2_2',
  cause: SafetyCause.Cliff,
  at: new Date().toISOString(),
  distance: 0.83,
  position: { x: 68.77, y: -0.2 },
};

describe('DashboardHeader', () => {
  let fixture: ComponentFixture<DashboardHeader>;
  let http: HttpTestingController;
  let alerts: SafetyAlertService;

  beforeEach(async () => {
    TestBed.configureTestingModule({
      providers: [
        provideHttpClient(),
        provideHttpClientTesting(),
        provideRouter([]),
        // The real one opens the live socket.
        { provide: RobotSocketService, useValue: { connected: signal(true) } },
      ],
    });
    http = TestBed.inject(HttpTestingController);
    alerts = TestBed.inject(SafetyAlertService);
    fixture = TestBed.createComponent(DashboardHeader);
    http.expectOne(`${environment.apiUrl}${ApiEndpoint.Robots}`).flush({ robots: [] });
    http
      .expectOne(`${environment.apiUrl}${ApiEndpoint.Alerts}?limit=${ALERT_CATCH_UP_LIMIT}`)
      .flush({ alerts: [], total: 0 });
    await fixture.whenStable();
  });

  afterEach(() => http.verify());

  function page(): HTMLElement {
    return fixture.nativeElement as HTMLElement;
  }

  function text(selector: string): string {
    return page().querySelector(selector)?.textContent?.trim().replace(/\s+/g, ' ') ?? '';
  }

  it('should show no alert while no robot has raised one', () => {
    expect(page().querySelector('.safety-alerts')).toBeNull();
  });

  it('should show an alert with its robot, its cause and the time it was raised', async () => {
    alerts.raise(CLIFF);
    await fixture.whenStable();

    expect(page().querySelector('.safety-alerts')?.getAttribute('role')).toBe('alert');
    expect(text('.safety-alert-robot')).toBe('go2_2');
    expect(text('.safety-alert-cause')).toBe(SAFETY_CAUSE_LABEL[SafetyCause.Cliff]);
    expect(text('.safety-alert-time')).toMatch(/^\d{2}:\d{2}:\d{2}$/);
    expect(page().querySelector('.safety-alert-time')?.getAttribute('datetime')).toBe(CLIFF.at);
    expect(text('.safety-alert-position')).toBe('près de (68,8 ; -0,2)');
  });

  it('should leave the position out when the alert has none', async () => {
    alerts.raise({ ...CLIFF, cause: SafetyCause.SensorSilent, position: null });
    await fixture.whenStable();

    expect(page().querySelector('.safety-alert-position')).toBeNull();
  });

  it('should take an alert away once the operator closes it, and leave the others', async () => {
    alerts.raise(CLIFF);
    alerts.raise({ ...CLIFF, id: 8, robot: 'go2_1' });
    await fixture.whenStable();

    page().querySelector<HTMLButtonElement>('.safety-alert-dismiss')?.click();
    await fixture.whenStable();

    const robots = [...page().querySelectorAll('.safety-alert-robot')].map(
      (robot) => robot.textContent,
    );
    expect(robots).toEqual(['go2_2']);
  });
});
