import { provideHttpClient } from '@angular/common/http';
import { HttpTestingController, provideHttpClientTesting } from '@angular/common/http/testing';
import { TestBed } from '@angular/core/testing';
import { Router, provideRouter } from '@angular/router';
import { vi } from 'vitest';
import { CommandService } from './command.service';
import {
  CommandAction,
  CommandPlan,
  CommandStatus,
  DashboardPage,
} from '@app/constants/interfaces/command.interface';
import { environment } from '@environments/environment';

const INTERPRET_URL = `${environment.apiUrl}/command/interpret`;
const EXECUTE_URL = `${environment.apiUrl}/command/execute`;

const PLAN: CommandPlan = {
  understood: true,
  summary: 'Démarrer puis ouvrir la carte.',
  steps: [
    { action: CommandAction.StartMission, robots: [], seconds: 0, page: DashboardPage.None },
    { action: CommandAction.OpenPage, robots: [], seconds: 0, page: DashboardPage.Maps },
  ],
};

describe('CommandService', () => {
  let service: CommandService;
  let http: HttpTestingController;

  beforeEach(() => {
    TestBed.configureTestingModule({
      providers: [provideHttpClient(), provideHttpClientTesting(), provideRouter([])],
    });
    service = TestBed.inject(CommandService);
    http = TestBed.inject(HttpTestingController);
  });

  afterEach(() => http.verify());

  it('should send the trimmed instruction and show the plan before running anything', () => {
    service.interpret('  démarre puis affiche la carte  ');
    const request = http.expectOne(INTERPRET_URL);
    expect(request.request.body).toEqual({ text: 'démarre puis affiche la carte' });
    request.flush(PLAN);

    expect(service.plan()).toEqual(PLAN);
    expect(service.statuses()).toEqual([null, null]);
    expect(service.status()).toBeNull();
  });

  it("should show the backend's reason when the instruction cannot be translated", () => {
    service.interpret('explore');
    http
      .expectOne(INTERPRET_URL)
      .flush(
        { message: 'ANTHROPIC_API_KEY is not set' },
        { status: 503, statusText: 'Unavailable' },
      );

    expect(service.error()).toBe('Erreur : ANTHROPIC_API_KEY is not set');
    expect(service.sending()).toBe(false);
  });

  it('should run the plan once confirmed, follow its progress and open the requested page', () => {
    const navigate = vi.spyOn(TestBed.inject(Router), 'navigate').mockResolvedValue(true);
    service.interpret('démarre puis affiche la carte');
    http.expectOne(INTERPRET_URL).flush(PLAN);

    service.confirm();
    const request = http.expectOne(EXECUTE_URL);
    expect(request.request.body).toEqual({ steps: PLAN.steps });
    service.update({ step: 0, status: CommandStatus.Done, message: '' });
    request.flush({ status: 'running', steps: 2 }, { status: 202, statusText: 'Accepted' });
    service.update({ step: null, status: CommandStatus.Finished, message: '' });

    expect(service.statuses()).toEqual([CommandStatus.Done, null]);
    expect(service.status()).toBe(CommandStatus.Finished);
    expect(navigate).toHaveBeenCalledWith(['/cartes']);
  });

  it('should start folded and unfold or fold on each toggle', () => {
    expect(service.expanded()).toBe(false);
    service.toggleExpanded();
    expect(service.expanded()).toBe(true);
    service.toggleExpanded();
    expect(service.expanded()).toBe(false);
  });

  it('should ignore the progress of a plan it did not launch', () => {
    service.interpret('démarre');
    http.expectOne(INTERPRET_URL).flush(PLAN);

    service.update({ step: 0, status: CommandStatus.Done, message: '' });

    expect(service.statuses()).toEqual([null, null]);
  });
});
