import { provideHttpClient } from '@angular/common/http';
import { provideHttpClientTesting } from '@angular/common/http/testing';
import { ComponentFixture, TestBed } from '@angular/core/testing';
import { OBSTACLE_MODELS } from '@app/constants/const/obstacle.const';
import { ObstacleService } from '@app/services/obstacle.service';
import { ObstaclePalette } from './obstacle-palette';

describe('ObstaclePalette', () => {
  let fixture: ComponentFixture<ObstaclePalette>;
  let obstacles: ObstacleService;

  const page = (): HTMLElement => fixture.nativeElement as HTMLElement;
  const button = (label: string): HTMLButtonElement =>
    [...page().querySelectorAll<HTMLButtonElement>('.shape-choice button')].filter(
      (candidate) => candidate.textContent?.trim() === label,
    )[0];

  beforeEach(async () => {
    TestBed.configureTestingModule({
      providers: [provideHttpClient(), provideHttpClientTesting()],
    });
    obstacles = TestBed.inject(ObstacleService);
    fixture = TestBed.createComponent(ObstaclePalette);
    await fixture.whenStable();
  });

  it('should offer every object of interest and every look-alike once Objet is chosen', async () => {
    button('Objet').click();
    await fixture.whenStable();

    const options = [...page().querySelectorAll('option')].map((option) => option.value);
    expect(options).toEqual(OBSTACLE_MODELS.map((choice) => choice.model));
    expect(obstacles.draft().model).toBe(OBSTACLE_MODELS[0].model);
    expect(page().querySelector('input[type="color"]')).toBeNull();
  });

  it('should keep the model chosen in the list', async () => {
    button('Objet').click();
    await fixture.whenStable();

    const select = page().querySelector('select') as HTMLSelectElement;
    select.value = 'chair_red';
    select.dispatchEvent(new Event('change'));

    expect(obstacles.draft().model).toBe('chair_red');
  });

  it('should go back to a shape, with its colour and sizes, when a shape is chosen', async () => {
    button('Objet').click();
    await fixture.whenStable();
    button('Cylindre').click();
    await fixture.whenStable();

    expect(obstacles.draft().model).toBeNull();
    expect(obstacles.draft().shape).toBe('cylinder');
    expect(page().querySelector('input[type="color"]')).not.toBeNull();
  });
});
