import { HttpClient, HttpErrorResponse } from '@angular/common/http';
import { Injectable, inject, signal } from '@angular/core';
import { Router } from '@angular/router';
import { ApiEndpoint } from '@app/constants/const/api.const';
import { PAGE_ROUTE } from '@app/constants/const/command.const';
import {
  CommandAction,
  CommandPlan,
  CommandProgress,
  CommandStatus,
} from '@app/constants/interfaces/command.interface';
import { environment } from '@environments/environment';

// Natural-language commands (R.F.21): the backend translates, the operator confirms, the backend runs.
@Injectable({ providedIn: 'root' })
export class CommandService {
  private readonly http = inject(HttpClient);
  private readonly router = inject(Router);
  private readonly currentPlan = signal<CommandPlan | null>(null);
  // One per step, null until the backend reports it.
  private readonly stepStatuses = signal<(CommandStatus | null)[]>([]);
  // null while the plan waits for the operator's confirmation.
  private readonly planStatus = signal<CommandStatus | null>(null);
  private readonly busy = signal(false);
  private readonly failure = signal<string | null>(null);
  // Folded by default; kept here so that a plan opening another page keeps it as it was.
  private readonly isExpanded = signal(false);

  readonly plan = this.currentPlan.asReadonly();
  readonly statuses = this.stepStatuses.asReadonly();
  readonly status = this.planStatus.asReadonly();
  readonly sending = this.busy.asReadonly();
  readonly error = this.failure.asReadonly();
  readonly expanded = this.isExpanded.asReadonly();

  toggleExpanded(): void {
    this.isExpanded.update((expanded) => !expanded);
  }

  interpret(text: string): void {
    const instruction = text.trim();
    if (!instruction || this.busy()) {
      return;
    }
    this.dismiss();
    this.busy.set(true);
    this.http
      .post<CommandPlan>(`${environment.apiUrl}${ApiEndpoint.CommandInterpret}`, {
        text: instruction,
      })
      .subscribe({
        next: (plan) => {
          this.busy.set(false);
          this.currentPlan.set(plan);
          this.stepStatuses.set(plan.steps.map(() => null));
        },
        error: (error: HttpErrorResponse) => this.fail(error),
      });
  }

  confirm(): void {
    const plan = this.currentPlan();
    if (!plan?.understood || this.busy() || this.planStatus() !== null) {
      return;
    }
    this.busy.set(true);
    // Before the answer: the backend can report the first steps before it answers.
    this.planStatus.set(CommandStatus.Running);
    this.http
      .post(`${environment.apiUrl}${ApiEndpoint.CommandExecute}`, { steps: plan.steps })
      .subscribe({
        next: () => {
          this.busy.set(false);
          this.openRequestedPage(plan);
        },
        error: (error: HttpErrorResponse) => {
          this.planStatus.set(null);
          this.fail(error);
        },
      });
  }

  dismiss(): void {
    this.currentPlan.set(null);
    this.stepStatuses.set([]);
    this.planStatus.set(null);
    this.failure.set(null);
  }

  update(progress: CommandProgress): void {
    // Only the plan this dashboard launched, while it runs.
    if (this.planStatus() !== CommandStatus.Running) {
      return;
    }
    if (progress.step === null) {
      this.planStatus.set(progress.status);
      this.failure.set(progress.status === CommandStatus.Failed ? progress.message : null);
      return;
    }
    this.stepStatuses.update((statuses) =>
      statuses.map((status, index) => (index === progress.step ? progress.status : status)),
    );
  }

  private openRequestedPage(plan: CommandPlan): void {
    const page = plan.steps.filter((step) => step.action === CommandAction.OpenPage).at(-1)?.page;
    const route = page === undefined ? undefined : PAGE_ROUTE.get(page);
    if (route !== undefined) {
      void this.router.navigate([`/${route}`]);
    }
  }

  private fail(error: HttpErrorResponse): void {
    this.busy.set(false);
    const reason = (error.error as { message?: string } | null)?.message;
    this.failure.set(reason ? `Erreur : ${reason}` : 'Le serveur ne répond pas');
  }
}
