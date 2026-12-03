import { formatDuration } from '@app/utils/duration';

const UNDER_A_MINUTE = 45;
const TWO_MINUTES_FIVE = 125;
const ONE_HOUR_TWO_MINUTES = 3725;

describe('formatDuration', () => {
  it('should show seconds alone under a minute', () => {
    expect(formatDuration(0)).toBe('0 s');
    expect(formatDuration(UNDER_A_MINUTE)).toBe('45 s');
  });

  it('should show minutes and seconds under an hour', () => {
    expect(formatDuration(TWO_MINUTES_FIVE)).toBe('2 min 5 s');
  });

  it('should show hours and minutes from an hour on', () => {
    expect(formatDuration(ONE_HOUR_TWO_MINUTES)).toBe('1 h 2 min');
  });
});
