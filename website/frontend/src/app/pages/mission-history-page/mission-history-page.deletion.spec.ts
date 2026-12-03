import { TestBed } from '@angular/core/testing';
import { MissionStatus } from '@app/constants/types/mission-status.type';
import { MissionHistoryService } from '@app/services/mission-history.service';
import { MISSIONS } from './mission-history-page.fixture';
import { MISSIONS_URL, listUrl, useMissionHistoryPage } from './mission-history-page.harness';

describe('MissionHistoryPage deletion', () => {
  const {
    httpMock,
    whenStable,
    page,
    text,
    missionRow,
    answer,
    answerList,
    answerMission,
    click,
    findButton,
  } = useMissionHistoryPage();

  it('should delete an opened mission on a second click, and fetch the list again', async () => {
    await answerList();
    await click(missionRow(0));
    await answerMission(2, []);

    await click(findButton('.delete-one'));
    expect(text('.mission-actions .confirm-text')).toBe('Supprimer cette mission et son journal ?');
    await click(findButton('.mission-actions .danger-btn:not(.outline)'));
    const request = httpMock().expectOne(`${MISSIONS_URL}/2`);
    expect(request.request.method).toBe('DELETE');
    request.flush({ id: 2, message: 'Mission 2 supprimée' });
    TestBed.tick();
    await answerList();

    expect(text('.delete-result')).toBe('Mission 2 supprimée');
    expect(page().querySelector('.mission-actions')).toBeNull();
  });

  it('should not offer to delete a mission still running', async () => {
    await answer(listUrl(), {
      missions: [{ ...MISSIONS[0], status: MissionStatus.InProgress }],
      total: 1,
    });
    await click(missionRow(0));
    await answerMission(2, []);

    expect(findButton('.delete-one').disabled).toBe(true);
  });

  it('should delete every finished mission at once', async () => {
    await answerList();

    await click(findButton('.delete-all'));
    await click(findButton('.delete-tools .danger-btn:not(.outline)'));
    const request = httpMock().expectOne(MISSIONS_URL);
    expect(request.request.method).toBe('DELETE');
    request.flush({ deleted: 2, message: '2 mission(s) supprimée(s)' });
    TestBed.tick();
    await answerList();

    expect(text('.delete-result')).toBe('2 mission(s) supprimée(s)');
  });

  it('should say why a deletion was refused', async () => {
    await answerList();

    await click(findButton('.delete-all'));
    await click(findButton('.delete-tools .danger-btn:not(.outline)'));
    httpMock()
      .expectOne(MISSIONS_URL)
      .flush({ message: 'mission en cours' }, { status: 409, statusText: 'Conflict' });
    await whenStable();

    expect(text('.delete-result')).toBe('Refusé : mission en cours');
  });

  it('should delete nothing when the deletion is cancelled', async () => {
    await answerList();

    await click(findButton('.delete-all'));
    await click(findButton('.delete-tools .secondary-btn'));

    expect(page().querySelector('.delete-tools .confirm-text')).toBeNull();
  });

  function checkbox(index: number): HTMLInputElement {
    return page().querySelectorAll<HTMLInputElement>('.mission .mission-select')[index];
  }

  async function check(box: HTMLInputElement): Promise<void> {
    box.click();
    TestBed.tick();
  }

  it('should delete only the missions checked, on a second click', async () => {
    await answerList();
    expect(page().querySelector('.delete-selection')).toBeNull();

    await check(checkbox(1));
    expect(findButton('.delete-selection').textContent).toContain('Supprimer la sélection (1)');
    await click(findButton('.delete-selection'));
    expect(text('.delete-tools .confirm-text')).toBe('Supprimer 1 mission et son journal ?');
    await click(findButton('.delete-tools .danger-btn:not(.outline)'));
    const request = httpMock().expectOne(`${MISSIONS_URL}?ids=1`);
    expect(request.request.method).toBe('DELETE');
    request.flush({ deleted: 1, message: '1 mission(s) supprimée(s)' });
    TestBed.tick();
    await answerList();

    expect(text('.delete-result')).toBe('1 mission(s) supprimée(s)');
    expect(page().querySelector('.delete-selection')).toBeNull();
  });

  it('should check every finished mission at once, but not one still running', async () => {
    await answer(listUrl(), {
      missions: [{ ...MISSIONS[0], status: MissionStatus.InProgress }, MISSIONS[1]],
      total: 2,
    });

    expect(checkbox(0).disabled).toBe(true);
    await check(page().querySelector('.select-all') as HTMLInputElement);

    expect(checkbox(1).checked).toBe(true);
    expect(findButton('.delete-selection').textContent).toContain('(1)');
  });

  it('should forget a checked mission that starts running, and close its confirmation', async () => {
    await answerList();
    await check(checkbox(1));
    await click(findButton('.delete-selection'));

    TestBed.inject(MissionHistoryService).notifyChanged();
    TestBed.tick();
    await answer(listUrl(), {
      missions: [MISSIONS[0], { ...MISSIONS[1], status: MissionStatus.InProgress }],
      total: 2,
    });

    expect(page().querySelector('.delete-tools .confirm-text')).toBeNull();
    expect(page().querySelector('.delete-selection')).toBeNull();
    expect(checkbox(1).checked).toBe(false);
  });
});
