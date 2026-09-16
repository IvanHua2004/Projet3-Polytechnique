import { Injectable, inject } from '@angular/core';
import { SocketService } from './socket.service';
import { RobotStateStore, RobotStateUpdate } from './robot-state.store';

const STATE_UPDATED_EVENT = 'State updated';

@Injectable({
  providedIn: 'root',
})
export class RobotEventsService {
  private readonly socket = inject(SocketService);
  private readonly store = inject(RobotStateStore);

  // Ouvre la connexion si besoin et commence à écouter les changements de state
  listen(): void {
    this.socket.configureBaseSocketFeatures();
    this.socket.on<RobotStateUpdate>(STATE_UPDATED_EVENT, (update) => {
      this.store.setState(update.id, update.state);
    });
  }

  stopListening(): void {
    this.socket.off(STATE_UPDATED_EVENT);
  }
}
