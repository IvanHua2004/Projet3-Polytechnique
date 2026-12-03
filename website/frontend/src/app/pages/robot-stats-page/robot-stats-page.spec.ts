import { provideHttpClient } from '@angular/common/http';
import { HttpTestingController, provideHttpClientTesting } from '@angular/common/http/testing';
import { signal } from '@angular/core';
import { ComponentFixture, TestBed } from '@angular/core/testing';
import { provideRouter } from '@angular/router';
import { ApiEndpoint } from '@app/constants/const/api.const';
import { SimulationWorld } from '@app/constants/types/simulation-world.type';
import { RobotSocketService } from '@app/services/robot-socket.service';
import { SimulationService } from '@app/services/simulation.service';
import { environment } from '@environments/environment';
import { RobotStatsPage } from './robot-stats-page';

const RESET_URL = `${environment.apiUrl}${ApiEndpoint.SimulationReset}`;
const THRESHOLD_URL = `${environment.apiUrl}${ApiEndpoint.BatteryThreshold}`;
const IDENTIFY_URL = `${environment.apiUrl}${ApiEndpoint.Robots}/go2_2/identify`;

describe('RobotStatsPage simulation reset', () => {
  let fixture: ComponentFixture<RobotStatsPage>;
  let http: HttpTestingController;

  async function open(state: string, ...others: string[]): Promise<void> {
    fixture.detectChanges();
    http.expectOne(`${environment.apiUrl}${ApiEndpoint.Robots}`).flush({
      robots: [state, ...others].map((robotState, index) => ({
        id: `go2_${index + 1}`,
        state: robotState,
        battery: 80,
        distanceToHome: 0,
      })),
    });
    http.expectOne(THRESHOLD_URL).flush({ threshold: 55 });
    await fixture.whenStable();
  }

  beforeEach(() => {
    TestBed.configureTestingModule({
      providers: [
        provideHttpClient(),
        provideHttpClientTesting(),
        provideRouter([]),
        { provide: RobotSocketService, useValue: { connected: signal(true) } },
      ],
    });
    http = TestBed.inject(HttpTestingController);
    fixture = TestBed.createComponent(RobotStatsPage);
  });

  function page(): HTMLElement {
    return fixture.nativeElement as HTMLElement;
  }

  function text(selector: string): string {
    return page().querySelector(selector)?.textContent?.trim().replace(/\s+/g, ' ') ?? '';
  }

  async function click(selector: string): Promise<void> {
    const button = page().querySelector<HTMLButtonElement>(selector);
    if (!button) {
      throw new Error(`no ${selector}`);
    }
    button.click();
    await fixture.whenStable();
  }

  it('should stand with the mission buttons, and not in the header', async () => {
    await open('IDLE');

    const box = page().querySelector('.mission-action-buttons');
    expect(box?.querySelector('.reset-btn')?.textContent?.trim()).toBe(
      'Réinitialiser la simulation',
    );
    expect(box?.querySelector('.start-mission-btn')).not.toBeNull();
    expect(page().querySelector('app-dashboard-header .reset-btn')).toBeNull();
  });

  it('should reset only once confirmed', async () => {
    await open('IDLE');
    await click('.reset-btn');

    expect(text('.reset-confirm')).toContain('Sur quelle carte');
    http.expectNone(RESET_URL);

    await click('.reset-random-btn');
    const request = http.expectOne(RESET_URL);
    expect(request.request.body).toEqual({ world: SimulationWorld.Random });
    request.flush({ accepted: true, message: 'Lancée' });
    await fixture.whenStable();
    expect(page().querySelector('.reset-confirm')).toBeNull();
    expect(text('.reset-result')).toContain('Lancée');

    await click('.reset-dismiss');
    expect(page().querySelector('.reset-result')).toBeNull();
  });

  it('should reset on the hills and drop map when chosen', async () => {
    await open('IDLE');
    await click('.reset-btn');
    await click('.reset-tunnels-btn');

    expect(http.expectOne(RESET_URL).request.body).toEqual({ world: SimulationWorld.Tunnels });
  });

  it('should leave the simulation alone when cancelled', async () => {
    await open('IDLE');
    await click('.reset-btn');
    await click('.reset-cancel');

    expect(page().querySelector('.reset-confirm')).toBeNull();
    http.expectNone(RESET_URL);
  });

  it('should keep the stop button reachable while asking', async () => {
    await open('EXPLORING');
    await click('.reset-btn');

    expect(page().querySelector('.reset-confirm')).not.toBeNull();
    expect(page().querySelector<HTMLButtonElement>('.stop-mission-btn')?.disabled).toBe(false);
  });

  it('should show why a reset was refused', async () => {
    await open('IDLE');
    await click('.reset-btn');
    await click('.reset-random-btn');
    http
      .expectOne(RESET_URL)
      .flush({ message: 'déjà en cours' }, { status: 409, statusText: 'Conflict' });
    await fixture.whenStable();

    expect(text('.reset-result.error')).toContain('Refusé : déjà en cours');
  });

  it('should fetch the battery threshold again once the old simulation is gone', async () => {
    await open('IDLE');
    expect(text('.threshold-active-pill')).toContain('55%');

    TestBed.inject(SimulationService).forgetWorld();
    await fixture.whenStable();
    http.expectOne(THRESHOLD_URL).flush({ threshold: 30 });
    await fixture.whenStable();

    expect(text('.threshold-active-pill')).toContain('30%');
  });

  it('should not start a mission while a selected robot is identifying', async () => {
    await open('IDLE', 'IDLE');
    const cards = page().querySelectorAll<HTMLElement>('.robot-card');
    cards.forEach((card) => card.click());
    await fixture.whenStable();
    expect(page().querySelector<HTMLButtonElement>('.start-mission-btn')?.disabled).toBe(false);

    cards[1].querySelector<HTMLButtonElement>('.identify-button')?.click();
    await fixture.whenStable();

    expect(page().querySelector<HTMLButtonElement>('.start-mission-btn')?.disabled).toBe(true);
    expect(text('.mission-action-hint')).toContain('Identification en cours (go2_2)');

    http.expectOne(IDENTIFY_URL).flush({}, { status: 409, statusText: 'Conflict' });
    await fixture.whenStable();
    expect(page().querySelector<HTMLButtonElement>('.start-mission-btn')?.disabled).toBe(false);
  });
});
