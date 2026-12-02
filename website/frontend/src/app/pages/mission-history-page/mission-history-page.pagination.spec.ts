import { TestBed } from '@angular/core/testing';
import { MissionSort } from '@app/constants/types/mission-sort.type';
import { SortOrder } from '@app/constants/types/sort-order.type';
import { MISSIONS } from './mission-history-page.fixture';
import {
  DEFAULT_LIMIT,
  MISSIONS_URL,
  listUrl,
  useMissionHistoryPage,
} from './mission-history-page.harness';

const TOTAL = 25;

describe('MissionHistoryPage pagination', () => {
  const { httpMock, page, text, answer, click, sortButton, findButton } = useMissionHistoryPage();

  it('should paginate missions when total exceeds the selected limit', async () => {
    await answer(listUrl(), { missions: MISSIONS, total: TOTAL });

    expect(text('.page-info')).toBe('Page 1 sur 3');
    const [prevBtn, nextBtn] = [...page().querySelectorAll<HTMLButtonElement>('.page-btn')];
    expect(prevBtn.disabled).toBe(true);
    expect(nextBtn.disabled).toBe(false);

    await click(nextBtn);
    await answer(`${listUrl()}&page=2`, { missions: MISSIONS, total: TOTAL });
    expect(text('.page-info')).toBe('Page 2 sur 3');

    await click(sortButton('Distance'));
    await answer(listUrl(DEFAULT_LIMIT, MissionSort.Distance, SortOrder.Descending), {
      missions: MISSIONS,
      total: TOTAL,
    });
    expect(text('.page-info')).toBe('Page 1 sur 3');
  });

  it('should return to the first page after deleting the last page of missions', async () => {
    await answer(listUrl(), { missions: MISSIONS, total: 11 });

    await click(findButton('.page-btn:last-child'));
    await answer(`${listUrl()}&page=2`, { missions: [MISSIONS[0]], total: 11 });

    await click(findButton('.delete-all'));
    await click(findButton('.delete-tools .danger-btn:not(.outline)'));
    httpMock()
      .expectOne({ method: 'DELETE', url: MISSIONS_URL })
      .flush({ message: 'Missions supprimées' });
    TestBed.tick();

    await answer(listUrl(), { missions: MISSIONS, total: 10 });
    expect(text('.page-info')).toBe('');
    expect(text('.mission-total')).toBe('2 sur 10 missions');
    expect(page().querySelectorAll('.mission-row').length).toBe(2);
    expect(text('.message')).not.toContain('Aucune mission enregistrée');
  });
});
