import { ComponentFixture, TestBed } from '@angular/core/testing';
import { SEMANTIC_CATEGORY_MAP } from '@app/constants/const/semantic.const';
import { SemanticObject } from '@app/constants/interfaces/semantic-object.interface';
import { SemanticMarker } from './semantic-marker';

const MAP_CENTRE_PERCENT = 50;
const CONE: SemanticObject = {
  id: 'go2_1:pillar:3',
  category: 'pillar',
  x: 4.17,
  y: -1.67,
  confidence: 0.86,
  detectedBy: 'go2_1, go2_2',
};

describe('SemanticMarker', () => {
  let fixture: ComponentFixture<SemanticMarker>;

  const text = (selector: string): string[] =>
    [...(fixture.nativeElement as HTMLElement).querySelectorAll(selector)].map(
      (element) => element.textContent?.replace(/\s+/g, ' ').trim() ?? '',
    );

  beforeEach(async () => {
    fixture = TestBed.createComponent(SemanticMarker);
    fixture.componentRef.setInput('object', CONE);
    fixture.componentRef.setInput('meta', SEMANTIC_CATEGORY_MAP.get('pillar'));
    fixture.componentRef.setInput('left', MAP_CENTRE_PERCENT);
    fixture.componentRef.setInput('top', MAP_CENTRE_PERCENT);
    await fixture.whenStable();
  });

  it('should show the category badge and name', () => {
    expect(text('.badge')).toEqual(['▲']);
    expect(text('.card-name')).toEqual(['Cône de signalisation']);
  });

  it('should give the position, the confidence in percent and the robots that saw it', () => {
    const [position, confidence, robots] = text('.card-value');

    expect(position).toContain('4.17');
    expect(position).toContain('-1.67');
    expect(confidence).toBe('86%');
    expect(robots).toBe('go2_1, go2_2');
  });
});
