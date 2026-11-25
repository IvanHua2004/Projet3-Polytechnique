import { provideHttpClient } from '@angular/common/http';
import { HttpTestingController, provideHttpClientTesting } from '@angular/common/http/testing';
import { TestBed } from '@angular/core/testing';
import { ApiEndpoint } from '@app/constants/const/api.const';
import { SemanticObjectService } from '@app/services/semantic-object.service';
import { environment } from '@environments/environment';

describe('SemanticObjectService', () => {
  let service: SemanticObjectService;
  let http: HttpTestingController;

  beforeEach(() => {
    TestBed.configureTestingModule({
      providers: [provideHttpClient(), provideHttpClientTesting()],
    });
    service = TestBed.inject(SemanticObjectService);
    http = TestBed.inject(HttpTestingController);
    http.expectOne(`${environment.apiBaseUrl}${ApiEndpoint.SemanticObjects}`).flush({ objects: [] });
  });

  afterEach(() => {
    http.verify();
  });

  it('stores semantic objects from socket updates', () => {
    const sample = [
      { id: 'hazard-1', category: 'hazard', x: -4.0, y: 3.5, confidence: 0.9, detectedBy: 'go2_1' },
    ];
    service.set(sample);
    expect(service.all()).toEqual(sample);
  });
});
