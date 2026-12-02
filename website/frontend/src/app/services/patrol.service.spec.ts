import { provideHttpClient } from '@angular/common/http';
import { HttpTestingController, provideHttpClientTesting } from '@angular/common/http/testing';
import { signal } from '@angular/core';
import { TestBed } from '@angular/core/testing';
import { ApiEndpoint } from '@app/constants/const/api.const';
import { Patrol, PatrolSnapshot } from '@app/constants/interfaces/patrol.interface';
import { TrajectoryMode, TrajectoryStatus } from '@app/constants/interfaces/trajectory.interface';
import { ContractState } from '@app/constants/types/contract-state.type';
import { MapDataService } from '@app/services/map-data.service';
import { TrajectoryService } from '@app/services/trajectory.service';
import { environment } from '@environments/environment';
import { PatrolService } from './patrol.service';

const PATROL_URL = `${environment.apiUrl}${ApiEndpoint.Patrol}`;
const START_URL = `${environment.apiUrl}${ApiEndpoint.PatrolStart}`;
const STOP_URL = `${environment.apiUrl}${ApiEndpoint.PatrolStop}`;
const CHECKPOINTS_URL = `${environment.apiUrl}${ApiEndpoint.PatrolCheckpoints}`;
const GO2_1 = 'go2_1';
const GO2_2 = 'go2_2';
const UNKNOWN_ROBOT = 'go2_9';
const LOOP = [
  { x: 1, y: 2 },
  { x: 3, y: 4 },
];
// Exploration has reached as far west as this, in the tests that move it.
const WEST_OF_OTHER_LOOP_M = -2;
const OTHER_LOOP = [
  { x: -1, y: 0 },
  { x: -1, y: -2 },
  { x: 0, y: -2 },
];

function snapshot(id: number, missionId = 1): PatrolSnapshot {
  return {
    id,
    missionId,
    robot: 'go2_1',
    checkpoint: 0,
    checkpointCount: 2,
    lap: 1,
    at: '2026-11-25T17:00:00+00:00',
    position: LOOP[0],
    hasImage: true,
    image: `/api/missions/${missionId}/snapshots/${id}/image`,
  };
}

function patrol(running: boolean, snapshots: PatrolSnapshot[] = []): Patrol {
  return {
    id: 1,
    startedAt: '2026-11-25T17:00:00+00:00',
    running,
    robots: ['go2_1'],
    checkpoints: { [GO2_1]: LOOP },
    snapshots,
  };
}

describe('PatrolService', () => {
  let service: PatrolService;
  let http: HttpTestingController;

  function robots(go2Two = ContractState.Idle): object {
    return {
      robots: [
        { id: 'go2_1', state: ContractState.Idle, battery: null },
        { id: 'go2_2', state: go2Two, battery: null },
      ],
    };
  }

  function draw(robotId: string, points: { x: number; y: number }[]): void {
    service.selectRobot(robotId);
    points.forEach((point) => service.addCheckpoint(point));
  }

  function setUp(go2Two = ContractState.Idle, current: Patrol | null = null): void {
    TestBed.configureTestingModule({
      providers: [provideHttpClient(), provideHttpClientTesting()],
    });
    service = TestBed.inject(PatrolService);
    http = TestBed.inject(HttpTestingController);
    http.expectOne(`${environment.apiUrl}${ApiEndpoint.Robots}`).flush(robots(go2Two));
    http.expectOne(PATROL_URL).flush({ patrol: current });
  }

  // Everything east of the frontier is mapped.
  function exploredEastOf(frontierM: number) {
    const frontier = signal(frontierM);
    vi.spyOn(TestBed.inject(MapDataService), 'isExplored').mockImplementation(
      (point) => point.x >= frontier(),
    );
    return frontier;
  }

  afterEach(() => http.verify());

  it('should only launch the robots whose loop has at least two checkpoints', () => {
    setUp();
    draw('go2_1', LOOP);
    draw('go2_2', OTHER_LOOP.slice(0, 1));

    expect(service.launchable()).toEqual(['go2_1']);
  });

  it('should not launch a robot that is not online', () => {
    setUp(ContractState.NotReady);
    draw('go2_2', OTHER_LOOP);

    expect(service.launchable()).toEqual([]);
  });

  it('should refuse a checkpoint in an unexplored part of the map, and say why', () => {
    setUp();
    exploredEastOf(0);

    draw('go2_2', OTHER_LOOP.slice(0, 1));

    expect(service.draftOf('go2_2')).toEqual([]);
    expect(service.results()[0].ok).toBe(false);
    expect(service.results()[0].message).toContain('zone non explorée');
  });

  it('should hold back a loaded loop until exploration reaches all its checkpoints', () => {
    setUp();
    const frontier = exploredEastOf(0);
    service.loadConfiguration();
    http.expectOne(CHECKPOINTS_URL).flush({ robots: { [GO2_2]: OTHER_LOOP } });

    expect(service.unexploredOf('go2_2')).toEqual([0, 1]);
    expect(service.launchable()).toEqual([]);

    frontier.set(WEST_OF_OTHER_LOOP_M);

    expect(service.unexploredOf('go2_2')).toEqual([]);
    expect(service.launchable()).toEqual(['go2_2']);
  });

  it('should send every robot its own loop in one request, then load the patrol', () => {
    setUp();
    draw('go2_1', LOOP);
    draw('go2_2', OTHER_LOOP);

    service.start();

    const request = http.expectOne(START_URL);
    expect(request.request.method).toBe('POST');
    expect(request.request.body).toEqual({ robots: { [GO2_1]: LOOP, [GO2_2]: OTHER_LOOP } });
    request.flush({
      results: {
        [GO2_1]: { accepted: true, message: 'Patrolling' },
        [GO2_2]: { accepted: true, message: 'Patrolling' },
      },
      missionId: 1,
    });
    http.expectOne(PATROL_URL).flush({ patrol: patrol(true) });

    expect(service.results().every((result) => result.ok)).toBe(true);
    expect(service.drafts().size).toBe(0);
    expect(service.running()).toBe(true);
  });

  it('should keep the loop of a robot that refused, and say why', () => {
    setUp();
    draw('go2_1', LOOP);
    draw('go2_2', OTHER_LOOP);

    service.start();
    http.expectOne(START_URL).flush(
      {
        results: {
          [GO2_1]: { accepted: false, message: 'The robot is busy' },
          [GO2_2]: { accepted: false, message: 'Nav2 is not available' },
        },
      },
      { status: 409, statusText: 'Conflict' },
    );
    http.expectOne(PATROL_URL).flush({ patrol: null });

    expect(service.results().map((result) => result.message)).toEqual([
      'go2_1 : Refusé : The robot is busy',
      'go2_2 : Refusé : Nav2 is not available',
    ]);
    expect(service.draftOf('go2_2')).toEqual(OTHER_LOOP);
  });

  it('should say when the server does not answer', () => {
    setUp();
    draw('go2_1', LOOP);

    service.start();
    http.expectOne(START_URL).error(new ProgressEvent('error'));
    http.expectOne(PATROL_URL).flush({ patrol: null });

    expect(service.results()).toEqual([{ ok: false, message: 'Le serveur ne répond pas' }]);
  });

  it('should load the configured checkpoints of the robots it knows', () => {
    setUp();

    service.loadConfiguration();
    http
      .expectOne(CHECKPOINTS_URL)
      .flush({ robots: { [GO2_2]: OTHER_LOOP, [UNKNOWN_ROBOT]: LOOP } });

    expect([...service.drafts().keys()]).toEqual(['go2_2']);
    expect(service.plannedRobotId()).toBe('go2_2');
    expect(service.results()[0].ok).toBe(true);
  });

  it('should add a snapshot of the patrol it shows once', () => {
    setUp(ContractState.Idle, patrol(true, [snapshot(1)]));

    service.addSnapshot(snapshot(2));
    service.addSnapshot(snapshot(2));

    expect(service.snapshots().map((known) => known.id)).toEqual([1, 2]);
  });

  it('should load a patrol it does not know of when one of its snapshots arrives', () => {
    setUp();

    service.addSnapshot(snapshot(1, 2));

    http.expectOne(PATROL_URL).flush({ patrol: { ...patrol(true, [snapshot(1, 2)]), id: 2 } });
    expect(service.snapshots().length).toBe(1);
  });

  it('should stop the patrol', () => {
    setUp(ContractState.Idle, patrol(true));

    service.stop();

    const request = http.expectOne(STOP_URL);
    expect(request.request.method).toBe('POST');
    request.flush({ results: { [GO2_1]: { accepted: true, message: 'Stop forwarded' } } });
    expect(service.results()).toEqual([{ ok: true, message: 'go2_1 : patrouille arrêtée' }]);
  });

  it('should tell where a robot is in its loop while the patrol runs', () => {
    setUp(ContractState.Idle, patrol(true));
    const update = {
      id: 'go2_1',
      status: TrajectoryStatus.Running,
      waypointIndex: 1,
      waypointCount: 2,
      waypoints: LOOP,
      message: '',
      patrol: true,
      lap: 3,
      mode: TrajectoryMode.Waypoints,
    };

    TestBed.inject(TrajectoryService).update(update);

    expect(service.progressOf('go2_1')).toEqual(update);
    expect(service.progressOf('go2_2')).toBeUndefined();
  });
});
