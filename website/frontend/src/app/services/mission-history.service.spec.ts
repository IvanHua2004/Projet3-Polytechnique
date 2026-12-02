/* eslint-disable @typescript-eslint/no-magic-numbers */
import { HttpErrorResponse, provideHttpClient } from '@angular/common/http';
import { HttpTestingController, provideHttpClientTesting } from '@angular/common/http/testing';
import { TestBed } from '@angular/core/testing';
import { ApiEndpoint } from '@app/constants/const/api.const';
import { SNAPSHOTS_PATH } from '@app/constants/const/patrol.const';
import { MapUpdate } from '@app/constants/interfaces/map-update.interface';
import { MissionSort } from '@app/constants/types/mission-sort.type';
import { SortOrder } from '@app/constants/types/sort-order.type';
import { environment } from '@environments/environment';
import { MissionHistoryService } from './mission-history.service';

const MISSIONS_URL = `${environment.apiUrl}${ApiEndpoint.Missions}`;
const ANALYSIS_URL = `${environment.apiUrl}${ApiEndpoint.MissionAnalysis}`;
const SAMPLE_MAP: MapUpdate = {
  image: 'data:image/png;base64,iVBORw0KGgo=',
  width: 10,
  height: 10,
  resolution: 0.05,
  origin: { x: 0, y: 0 },
};

describe('MissionHistoryService', () => {
  let service: MissionHistoryService;
  let http: HttpTestingController;

  beforeEach(() => {
    TestBed.configureTestingModule({
      providers: [provideHttpClient(), provideHttpClientTesting()],
    });
    service = TestBed.inject(MissionHistoryService);
    http = TestBed.inject(HttpTestingController);
  });

  afterEach(() => http.verify());

  it('should increment the change signal when notified', () => {
    expect(service.changes()).toBe(0);
    service.notifyChanged();
    expect(service.changes()).toBe(1);
  });

  it('should request paginated missions when limit and page > 1 are given', () => {
    service.list(10, MissionSort.Date, SortOrder.Descending, 2).subscribe();

    const req = http.expectOne(`${MISSIONS_URL}?limit=10&sort=date&order=desc&page=2`);
    expect(req.request.method).toBe('GET');
    req.flush({ missions: [], total: 0 });
  });

  it('should omit limit and page when all missions are requested', () => {
    service.list(null, MissionSort.Distance, SortOrder.Ascending, 3).subscribe();

    const req = http.expectOne(`${MISSIONS_URL}?sort=distance&order=asc`);
    expect(req.request.method).toBe('GET');
    req.flush({ missions: [], total: 0 });
  });

  it('should build map export URLs in PGM, YAML, PNG, and JPG formats', () => {
    expect(service.mapPgmUrl(4)).toBe(`${MISSIONS_URL}/4/map/pgm`);
    expect(service.mapYamlUrl(4)).toBe(`${MISSIONS_URL}/4/map/yaml`);
    expect(service.mapPngUrl(4)).toBe(`${MISSIONS_URL}/4/map/png`);
    expect(service.mapJpgUrl(4)).toBe(`${MISSIONS_URL}/4/map/jpg`);
  });

  it('should delete one mission, all finished missions, or selected IDs', () => {
    service.remove(7).subscribe();
    const one = http.expectOne(`${MISSIONS_URL}/7`);
    expect(one.request.method).toBe('DELETE');
    one.flush({ id: 7, message: 'Mission 7 supprimée' });

    service.removeFinished().subscribe();
    const all = http.expectOne(MISSIONS_URL);
    expect(all.request.method).toBe('DELETE');
    all.flush({ deleted: 3, message: '3 mission(s) supprimée(s)' });

    service.removeSome([2, 5]).subscribe();
    const selected = http.expectOne(`${MISSIONS_URL}?ids=2,5`);
    expect(selected.request.method).toBe('DELETE');
    selected.flush({ deleted: 2, message: '2 mission(s) supprimée(s)' });
  });

  it('should fetch comparative analysis, mission logs, and patrol snapshots', () => {
    service.analysis().subscribe();
    http.expectOne(ANALYSIS_URL).flush({ missions: [] });

    service.logs(3).subscribe();
    http.expectOne(`${MISSIONS_URL}/3/logs`).flush({
      id: 3,
      startedAt: '2026-11-01T00:00:00+00:00',
      events: [],
      distances: {},
      duration: 60,
      robots: ['go2_1'],
      status: 'finished',
    });

    let photos: unknown[] = [];
    service.snapshots(3).subscribe((result) => {
      photos = result;
    });
    http.expectOne(`${MISSIONS_URL}/3/${SNAPSHOTS_PATH}`).flush({ snapshots: [] });
    expect(photos).toEqual([]);
  });

  it('should return null on 404 when fetching a mission map and rethrow server errors', () => {
    let missingMap: MapUpdate | null | undefined;
    service.map(9).subscribe((value) => {
      missingMap = value;
    });
    http
      .expectOne(`${MISSIONS_URL}/9/map`)
      .flush({ status: 'error' }, { status: 404, statusText: 'Not Found' });
    expect(missingMap).toBeNull();

    let presentMap: MapUpdate | null = null;
    service.map(10).subscribe((value) => {
      presentMap = value;
    });
    http.expectOne(`${MISSIONS_URL}/10/map`).flush(SAMPLE_MAP);
    expect(presentMap).toEqual(SAMPLE_MAP);

    let receivedError: HttpErrorResponse | undefined;
    service.map(11).subscribe({
      error: (err: HttpErrorResponse) => {
        receivedError = err;
      },
    });
    http
      .expectOne(`${MISSIONS_URL}/11/map`)
      .flush({ status: 'error' }, { status: 500, statusText: 'Server Error' });
    expect(receivedError?.status).toBe(500);
  });
});
