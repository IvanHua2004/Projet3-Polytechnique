import { Injectable, Signal, computed, signal } from '@angular/core';

// Aligné sur l'enum RobotState du contrat d'API
export type RobotState = 'IDLE' | 'MOVING' | 'RETURNING' | 'ERROR' | 'OFFLINE';

export interface RobotStateUpdate {
  id: string;
  state: RobotState;
}

@Injectable({
  providedIn: 'root',
})
export class RobotStateStore {
  private readonly states = signal<Record<string, RobotState>>({});

  // Vue lecture seule de tous les states, indexés par id de robot
  readonly all = this.states.asReadonly();

  setState(id: string, state: RobotState): void {
    this.states.update((current) => ({ ...current, [id]: state }));
  }

  getState(id: string): RobotState | undefined {
    return this.states()[id];
  }

  // Signal réactif du state d'un robot précis, pour binding dans un composant
  stateOf(id: string): Signal<RobotState | undefined> {
    return computed(() => this.states()[id]);
  }

  remove(id: string): void {
    this.states.update((current) => {
      const next = { ...current };
      delete next[id];
      return next;
    });
  }

  clear(): void {
    this.states.set({});
  }
}
