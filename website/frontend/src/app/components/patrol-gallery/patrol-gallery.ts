import { DatePipe } from '@angular/common';
import { Component, computed, input, signal } from '@angular/core';
import { SNAPSHOT_TIME_FORMAT } from '@app/constants/const/patrol.const';
import { PatrolSnapshot } from '@app/constants/interfaces/patrol.interface';

interface RobotGallery {
  robot: string;
  snapshots: PatrolSnapshot[];
}

// The photos of a patrol, robot by robot (R.F.29): the last one of each checkpoint, or every lap.
@Component({
  selector: 'app-patrol-gallery',
  imports: [DatePipe],
  templateUrl: './patrol-gallery.html',
  styleUrl: './patrol-gallery.scss',
})
export class PatrolGallery {
  readonly snapshots = input.required<PatrolSnapshot[]>();

  protected readonly everyLap = signal(false);
  protected readonly timeFormat = SNAPSHOT_TIME_FORMAT;

  protected readonly galleries = computed<RobotGallery[]>(() => {
    const byRobot = new Map<string, PatrolSnapshot[]>();
    this.snapshots().forEach((snapshot) =>
      byRobot.set(snapshot.robot, [...(byRobot.get(snapshot.robot) ?? []), snapshot]),
    );
    return [...byRobot]
      .sort(([first], [second]) => first.localeCompare(second))
      .map(([robot, snapshots]) => ({
        robot,
        snapshots: this.everyLap()
          ? [...snapshots].reverse()
          : this.lastOfEachCheckpoint(snapshots),
      }));
  });

  protected toggleEveryLap(): void {
    this.everyLap.update((everyLap) => !everyLap);
  }

  private lastOfEachCheckpoint(snapshots: PatrolSnapshot[]): PatrolSnapshot[] {
    const last = new Map<number, PatrolSnapshot>();
    snapshots.forEach((snapshot) => last.set(snapshot.checkpoint, snapshot));
    return [...last.values()].sort((first, second) => first.checkpoint - second.checkpoint);
  }
}
