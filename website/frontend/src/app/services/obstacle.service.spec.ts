/* eslint-disable @typescript-eslint/no-magic-numbers */
import { provideHttpClient } from '@angular/common/http';
import { HttpTestingController, provideHttpClientTesting } from '@angular/common/http/testing';
import { TestBed } from '@angular/core/testing';
import { ObstacleService } from './obstacle.service';
import { ApiEndpoint } from '@app/constants/const/api.const';
import { DEFAULT_OBSTACLE_DRAFT } from '@app/constants/const/obstacle.const';
import { Obstacle } from '@app/constants/interfaces/obstacle.interface';
import { environment } from '@environments/environment';

const URL = `${environment.apiUrl}${ApiEndpoint.Obstacles}`;
const BOX: Obstacle = {
  name: 'obstacle_1',
  shape: 'box',
  color: '#e6661a',
  size: 0.5,
  height: 1,
  x: 2,
  y: -1.5,
};

describe('ObstacleService', () => {
  let service: ObstacleService;
  let http: HttpTestingController;

  beforeEach(() => {
    TestBed.configureTestingModule({
      providers: [provideHttpClient(), provideHttpClientTesting()],
    });
    service = TestBed.inject(ObstacleService);
    http = TestBed.inject(HttpTestingController);
  });

  afterEach(() => http.verify());

  it('should send the draft with the world point it was dropped on', () => {
    service.draft.set({ ...DEFAULT_OBSTACLE_DRAFT, shape: 'cylinder', color: '#3b82f6' });
    service.place(2, -1.5);

    const request = http.expectOne(URL);
    expect(request.request.method).toBe('POST');
    expect(request.request.body).toEqual({
      shape: 'cylinder',
      color: '#3b82f6',
      size: DEFAULT_OBSTACLE_DRAFT.size,
      height: DEFAULT_OBSTACLE_DRAFT.height,
      force: false,
      x: 2,
      y: -1.5,
    });
    request.flush({ obstacle: BOX, message: 'spawned obstacle_1' });

    expect(service.lastResult()).toEqual({
      ok: true,
      message: 'obstacle_1 ajouté en (2,00 ; -1,50)',
    });
    expect(service.placing()).toBe(false);
  });

  it('should send only the model, the force and the point for an object', () => {
    service.draft.set({ ...DEFAULT_OBSTACLE_DRAFT, model: 'construction_cone', color: '#3b82f6' });
    service.place(1, 2);

    const request = http.expectOne(URL);
    expect(request.request.body).toEqual({ model: 'construction_cone', force: false, x: 1, y: 2 });
    request.flush({
      obstacle: { ...BOX, model: 'construction_cone' },
      message: 'spawned obstacle_1',
    });
  });

  it("should report the robot's reason when a drop is refused", () => {
    service.place(4.9, 0);

    http
      .expectOne(URL)
      .flush(
        { message: 'refused at (4.90, 0.00): against wall_east' },
        { status: 409, statusText: 'Conflict' },
      );

    expect(service.lastResult()).toEqual({
      ok: false,
      message: 'Refusé : refused at (4.90, 0.00): against wall_east',
    });
    expect(service.placing()).toBe(false);
  });

  it('should take one drop at a time', () => {
    service.place(1, 1);
    service.place(2, 2);

    http.expectOne(URL).flush({ obstacle: BOX, message: 'spawned obstacle_1' });
  });

  it('should ask the backend to remove an obstacle by name', () => {
    service.remove('obstacle_1');

    const request = http.expectOne(`${URL}/obstacle_1`);
    expect(request.request.method).toBe('DELETE');
    request.flush({ message: 'removed 1 obstacle' });

    expect(service.lastResult()).toEqual({ ok: true, message: 'obstacle_1 retiré' });
  });

  it('should show the list the socket sends', () => {
    service.set([BOX]);

    expect(service.all()).toEqual([BOX]);
  });
});
