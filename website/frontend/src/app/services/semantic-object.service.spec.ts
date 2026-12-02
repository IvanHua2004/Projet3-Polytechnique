import { TestBed } from '@angular/core/testing';
import { SemanticObject } from '@app/constants/interfaces/semantic-object.interface';
import { SemanticObjectService } from '@app/services/semantic-object.service';

describe('SemanticObjectService', () => {
  let service: SemanticObjectService;

  beforeEach(() => {
    service = TestBed.inject(SemanticObjectService);
  });

  it('starts empty until the socket sends the list', () => {
    expect(service.all()).toEqual([]);
  });

  it('stores semantic objects from socket updates', () => {
    const sample: SemanticObject[] = [
      {
        id: 'go2_1:hazard:1',
        category: 'hazard',
        x: -4.0,
        y: 3.5,
        confidence: 0.9,
        detectedBy: 'go2_1',
      },
    ];
    service.set(sample);
    expect(service.all()).toEqual(sample);
  });
});
