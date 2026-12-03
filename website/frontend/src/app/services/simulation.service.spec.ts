import { provideHttpClient } from '@angular/common/http';
import { HttpTestingController, provideHttpClientTesting } from '@angular/common/http/testing';
import { TestBed } from '@angular/core/testing';
import { ApiEndpoint } from '@app/constants/const/api.const';
import { SimulationWorld } from '@app/constants/types/simulation-world.type';
import { GeofenceService } from '@app/services/geofence.service';
import { MapDataService } from '@app/services/map-data.service';
import { PatrolService } from '@app/services/patrol.service';
import { SimulationService } from '@app/services/simulation.service';
import { TrajectoryService } from '@app/services/trajectory.service';
import { TrajectoryMode, TrajectoryStatus } from '@app/constants/interfaces/trajectory.interface';
import { environment } from '@environments/environment';

const URL = `${environment.apiUrl}${ApiEndpoint.SimulationReset}`;

describe('SimulationService', () => {
  let service: SimulationService;
  let http: HttpTestingController;

  beforeEach(() => {
    TestBed.configureTestingModule({
      providers: [provideHttpClient(), provideHttpClientTesting()],
    });
    service = TestBed.inject(SimulationService);
    http = TestBed.inject(HttpTestingController);
    http.expectOne(`${environment.apiUrl}${ApiEndpoint.Robots}`).flush({ robots: [] });
    http.expectOne(`${environment.apiUrl}${ApiEndpoint.Patrol}`).flush({ patrol: null });
  });

  afterEach(() => http.verify());

  it('should ask the backend for a reset once, however many times it is clicked', () => {
    service.reset(SimulationWorld.Random);
    service.reset(SimulationWorld.Random);

    const request = http.expectOne(URL);
    expect(request.request.method).toBe('POST');
    expect(request.request.body).toEqual({ world: SimulationWorld.Random });
    expect(service.sending()).toBe(true);
    request.flush({ accepted: true, message: 'Réinitialisation lancée' });
    expect(service.sending()).toBe(false);
    expect(service.lastResult()).toEqual({ ok: true, message: 'Réinitialisation lancée' });
  });

  it('should ask for the world chosen', () => {
    service.reset(SimulationWorld.Tunnels);

    expect(http.expectOne(URL).request.body).toEqual({ world: SimulationWorld.Tunnels });
  });

  it('should say why a reset was refused', () => {
    service.reset(SimulationWorld.Random);
    http
      .expectOne(URL)
      .flush({ message: 'déjà en cours' }, { status: 409, statusText: 'Conflict' });

    expect(service.lastResult()).toEqual({ ok: false, message: 'Refusé : déjà en cours' });
  });

  it('should say when the server does not answer', () => {
    service.reset(SimulationWorld.Random);
    http.expectOne(URL).error(new ProgressEvent('error'));

    expect(service.lastResult()).toEqual({ ok: false, message: 'Le serveur ne répond pas' });
  });

  it('should forget everything placed on the old map', () => {
    const map = TestBed.inject(MapDataService);
    const trajectory = TestBed.inject(TrajectoryService);
    const patrol = TestBed.inject(PatrolService);
    const geofence = TestBed.inject(GeofenceService);
    map.setMap({ image: '', width: 1, height: 1, resolution: 1, origin: { x: 0, y: 0 } });
    trajectory.update({
      id: 'go2_1',
      status: TrajectoryStatus.Running,
      mode: TrajectoryMode.Waypoints,
      waypointIndex: 0,
      waypointCount: 1,
      waypoints: [{ x: 1, y: 1 }],
      message: '',
      patrol: false,
      lap: 0,
    });
    trajectory.setPlanning(true);
    patrol.selectRobot('go2_1');
    patrol.addCheckpoint({ x: 1, y: 1 });
    geofence.setDrawing(true);
    geofence.startDraft({ x: 0, y: 0 });

    service.forgetWorld();

    expect(map.current()).toBeNull();
    expect(trajectory.shownOnMap()).toEqual([]);
    expect(trajectory.planning()).toBe(false);
    expect(patrol.drafts().size).toBe(0);
    expect(geofence.draft()).toBeNull();
  });
});
