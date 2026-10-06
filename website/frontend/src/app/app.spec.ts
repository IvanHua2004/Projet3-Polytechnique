import { TestBed } from '@angular/core/testing';
import { App } from './app';

describe('App', () => {
  beforeEach(async () => {
    await TestBed.configureTestingModule({
      imports: [App],
    })
      .compileComponents();
  });

  it('should create the app', () => {
    const fixture = TestBed.createComponent(App);
    const app = fixture.componentInstance;
    expect(app).toBeTruthy();
  });

  it('should render the outlet the router fills', async () => {
    const fixture = TestBed.createComponent(App);
    await fixture.whenStable();
    const compiled = fixture.nativeElement as HTMLElement;
    // App is a shell: its whole template is the outlet. This replaces the
    // scaffold's assertion on a "Hello, frontend" heading, which no page has
    // rendered since the dashboard was written.
    expect(compiled.querySelector('router-outlet')).toBeTruthy();
  });
});
