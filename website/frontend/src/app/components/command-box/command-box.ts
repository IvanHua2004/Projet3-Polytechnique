import { Component, computed, inject } from '@angular/core';
import {
  ACTION_LABEL,
  ALL_ROBOTS_LABEL,
  MAX_INSTRUCTION_LENGTH,
  PAGE_LABEL,
  PLAN_STATUS_LABEL,
  STEP_STATUS_LABEL,
} from '@app/constants/const/command.const';
import {
  CommandAction,
  CommandStatus,
  CommandStep,
} from '@app/constants/interfaces/command.interface';
import { CommandService } from '@app/services/command.service';

@Component({
  selector: 'app-command-box',
  templateUrl: './command-box.html',
  styleUrl: './command-box.scss',
})
export class CommandBox {
  private readonly command = inject(CommandService);

  protected readonly plan = this.command.plan;
  protected readonly statuses = this.command.statuses;
  protected readonly status = this.command.status;
  protected readonly sending = this.command.sending;
  protected readonly error = this.command.error;
  protected readonly expanded = this.command.expanded;
  // Folded while a plan runs: the toggle says so.
  protected readonly running = computed(() => this.command.status() === CommandStatus.Running);
  protected readonly maxLength = MAX_INSTRUCTION_LENGTH;
  protected readonly stepStatusLabel = STEP_STATUS_LABEL;
  protected readonly planStatusLabel = PLAN_STATUS_LABEL;

  protected send(event: Event, input: HTMLInputElement): void {
    event.preventDefault();
    this.command.interpret(input.value);
  }

  protected toggle(): void {
    this.command.toggleExpanded();
  }

  protected confirm(): void {
    this.command.confirm();
  }

  protected dismiss(): void {
    this.command.dismiss();
  }

  protected describe(step: CommandStep): string {
    const label = ACTION_LABEL[step.action];
    if (step.action === CommandAction.Wait) {
      return `${label} ${step.seconds} s`;
    }
    if (step.action === CommandAction.OpenPage) {
      return `${label} ${PAGE_LABEL.get(step.page) ?? step.page}`;
    }
    return `${label} : ${step.robots.length ? step.robots.join(', ') : ALL_ROBOTS_LABEL}`;
  }
}
