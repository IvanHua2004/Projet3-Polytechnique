import { ComponentFixture, TestBed } from '@angular/core/testing';
import { PatrolSnapshot } from '@app/constants/interfaces/patrol.interface';
import { PatrolGallery } from './patrol-gallery';

type Shot = Pick<PatrolSnapshot, 'id' | 'robot' | 'checkpoint' | 'lap'> & { hasImage?: boolean };

function snapshot({ id, robot, checkpoint, lap, hasImage = true }: Shot): PatrolSnapshot {
  return {
    id,
    missionId: 1,
    robot,
    checkpoint,
    checkpointCount: 2,
    lap,
    at: '2026-11-25T17:00:00+00:00',
    position: { x: 0, y: 0 },
    hasImage,
    image: hasImage ? `/api/missions/1/snapshots/${id}/image` : null,
  };
}

// Two laps of go2_2, one checkpoint of go2_1 without a picture.
const SNAPSHOTS = [
  snapshot({ id: 1, robot: 'go2_2', checkpoint: 0, lap: 1 }),
  snapshot({ id: 2, robot: 'go2_2', checkpoint: 1, lap: 1 }),
  snapshot({ id: 3, robot: 'go2_1', checkpoint: 0, lap: 1, hasImage: false }),
  snapshot({ id: 4, robot: 'go2_2', checkpoint: 0, lap: 2 }),
];

describe('PatrolGallery', () => {
  let fixture: ComponentFixture<PatrolGallery>;

  beforeEach(() => {
    fixture = TestBed.createComponent(PatrolGallery);
    fixture.componentRef.setInput('snapshots', SNAPSHOTS);
    fixture.detectChanges();
  });

  function page(): HTMLElement {
    return fixture.nativeElement as HTMLElement;
  }

  function shownIds(): string[] {
    return [...page().querySelectorAll('.robot-gallery')].map((gallery) =>
      [...gallery.querySelectorAll('.snapshot-caption')]
        .map((caption) =>
          ['.snapshot-checkpoint', '.snapshot-lap']
            .map((part) => caption.querySelector(part)?.textContent?.trim())
            .join(' '),
        )
        .join(' | '),
    );
  }

  it('should show each robot, in order, with the last photo of each of its checkpoints', () => {
    expect(
      [...page().querySelectorAll('.robot-gallery-title')].map((title) => title.textContent),
    ).toEqual(['go2_1', 'go2_2']);
    expect(shownIds()).toEqual(['Point 1/2 Tour 1', 'Point 1/2 Tour 2 | Point 2/2 Tour 1']);
  });

  it('should show every photo, newest first, when asked', () => {
    page().querySelector<HTMLButtonElement>('.gallery-toggle')?.click();
    fixture.detectChanges();

    expect(shownIds()[1]).toBe('Point 1/2 Tour 2 | Point 2/2 Tour 1 | Point 1/2 Tour 1');
  });

  it('should say when the camera sent no picture', () => {
    expect(page().querySelector('.snapshot-missing')?.textContent).toBe(
      'Aucune image de la caméra',
    );
  });

  it('should say when there is no photo yet', () => {
    fixture.componentRef.setInput('snapshots', []);
    fixture.detectChanges();

    expect(page().querySelector('.message')).not.toBeNull();
    expect(page().querySelector('.gallery-toggle')).toBeNull();
  });
});
