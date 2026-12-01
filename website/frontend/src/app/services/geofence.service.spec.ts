import { provideHttpClient } from '@angular/common/http';
import { HttpTestingController, provideHttpClientTesting } from '@angular/common/http/testing';
import { signal } from '@angular/core';
import { TestBed } from '@angular/core/testing';
import { GeofenceService } from './geofence.service';
import { Geofence } from '@app/constants/interfaces/geofence.interface';
import { RobotStat } from '@app/constants/interfaces/robot-stat.interface';
import { RobotStatus } from '@app/constants/types/robot-status.type';
import { Slope } from '@app/constants/types/slope.type';
import { RobotDataService } from '@app/services/robot-data.service';
import { environment } from '@environments/environment';

const URL = `${environment.apiUrl}/geofence`;
const ZONE: Geofence = { min: { x: -1, y: -2 }, max: { x: 3, y: 1 } };
const NARROW: Geofence = { min: { x: 0, y: 0 }, max: { x: 1, y: 5 } };
const SMALL: Geofence = { min: { x: 0, y: 0 }, max: { x: 1.5, y: 2 } };
const ROUNDED_SQUARE: Geofence = { min: { x: -6.1, y: -5.1 }, max: { x: -4.1, y: -3.1 } };
// go2_state_manager's robot_radius, and a point nearer the edge than that.
const BODY_M = 0.35;
const TOO_CLOSE_M = 0.1;
const REFUSAL = "go2_2: The zone must contain this robot's base, at (2.50, 0.00)";

describe('GeofenceService', () => {
  let service: GeofenceService;
  let http: HttpTestingController;
  const robots = signal<RobotStat[]>([]);

  function robotWith(status: RobotStatus): RobotStat {
    return {
      id: 'go2_1',
      name: 'go2_1',
      status,
      slope: Slope.Flat,
      battery: 80,
      distanceToHome: null,
      zone: '',
      mission: null,
      timeRemainingMin: null,
      position: null,
      obstacles: [],
    };
  }

  function draw(zone: Geofence): void {
    service.startDraft(zone.max);
    service.extendDraft(zone.min);
    service.endDraft(null);
  }

  beforeEach(() => {
    TestBed.configureTestingModule({
      providers: [
        provideHttpClient(),
        provideHttpClientTesting(),
        { provide: RobotDataService, useValue: { all: robots } },
      ],
    });
    robots.set([]);
    service = TestBed.inject(GeofenceService);
    http = TestBed.inject(HttpTestingController);
  });

  afterEach(() => http.verify());

  it('should stop drawing and lock the zone while the fleet returns home', () => {
    service.set(ZONE);
    service.setDrawing(true);
    draw(ZONE);

    robots.set([robotWith(RobotStatus.Returning)]);
    TestBed.tick();

    expect(service.suspended()).toBe(true);
    expect(service.drawing()).toBe(false);
    expect(service.canApply()).toBe(false);

    robots.set([robotWith(RobotStatus.Online)]);
    expect(service.suspended()).toBe(false);
  });

  it('should draw the rectangle between the corner the drag started at and where it ends', () => {
    service.startDraft(ZONE.max);
    expect(service.dragging()).toBe(true);
    service.extendDraft(ZONE.min);
    service.endDraft(null);

    expect(service.draft()).toEqual(ZONE);
    expect(service.dragging()).toBe(false);
    expect(service.draftSize()).toEqual({ width: 4, height: 3, area: 12 });
    expect(service.draftProblem()).toBeNull();
  });

  it('should not apply a zone still being drawn', () => {
    service.startDraft(ZONE.max);
    service.extendDraft(ZONE.min);

    expect(service.canApply()).toBe(false);
  });

  it('should refuse a side shorter than the minimum', () => {
    draw(NARROW);

    expect(service.draftProblem()).toContain('Chaque côté');
    expect(service.canApply()).toBe(false);
  });

  it('should refuse a zone smaller than the minimum area', () => {
    draw(SMALL);

    expect(service.draftProblem()).toContain('au moins 4 m²');
    expect(service.canApply()).toBe(false);
  });

  it('should not refuse a 2 m square for rounding', () => {
    draw(ROUNDED_SQUARE);

    expect(service.draftProblem()).toBeNull();
  });

  it('should put the zone and keep it once the robots took it', () => {
    draw(ZONE);
    service.apply();

    const request = http.expectOne(URL);
    expect(request.request.method).toBe('PUT');
    expect(request.request.body).toEqual(ZONE);
    request.flush({ zone: ZONE, message: 'Safety zone set', results: {} });

    expect(service.current()).toEqual(ZONE);
    expect(service.draft()).toBeNull();
    expect(service.lastResult()?.ok).toBe(true);
  });

  it('should keep the drawing and say which robot refused it', () => {
    draw(ZONE);
    service.apply();

    http
      .expectOne(URL)
      .flush({ zone: null, message: REFUSAL }, { status: 409, statusText: 'Conflict' });

    expect(service.lastResult()).toEqual({ ok: false, message: `Refusé : ${REFUSAL}` });
    expect(service.draft()).toEqual(ZONE);
    expect(service.current()).toBeNull();
  });

  it('should say when the server does not answer', () => {
    draw(ZONE);
    service.apply();

    http.expectOne(URL).error(new ProgressEvent('error'));

    expect(service.lastResult()).toEqual({ ok: false, message: 'Le serveur ne répond pas' });
  });

  it('should remove the zone in force', () => {
    service.set(ZONE);
    service.remove();

    const request = http.expectOne(URL);
    expect(request.request.method).toBe('DELETE');
    request.flush({ zone: null, message: 'Safety zone removed', results: {} });

    expect(service.current()).toBeNull();
  });

  it('should allow any point without a zone, and only the points inside one', () => {
    expect(service.allows({ x: 10, y: 10 })).toBe(true);
    service.set(ZONE);
    expect(service.allows({ x: 0, y: 0 })).toBe(true);
    expect(service.allows({ x: 10, y: 10 })).toBe(false);
  });

  it('should forget the drawing once the tool is put away', () => {
    service.setDrawing(true);
    draw(ZONE);
    service.setDrawing(false);

    expect(service.drawing()).toBe(false);
    expect(service.draft()).toBeNull();
  });

  it('should keep a rectangle started while the zone was being applied', () => {
    draw(ZONE);
    service.apply();
    service.startDraft(NARROW.min);
    service.extendDraft(NARROW.max);

    http.expectOne(URL).flush({ zone: ZONE, message: 'Safety zone set', results: {} });

    expect(service.current()).toEqual(ZONE);
    expect(service.draft()).toEqual(NARROW);
    expect(service.dragging()).toBe(true);
  });

  it('should refuse a point the robot body would not fit around', () => {
    service.set(ZONE);

    expect(service.allows({ x: ZONE.max.x - TOO_CLOSE_M, y: 0 })).toBe(false);
    expect(service.allows({ x: ZONE.max.x - BODY_M, y: 0 })).toBe(true);
  });
});
