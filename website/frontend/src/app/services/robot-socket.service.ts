import { Injectable, inject } from '@angular/core';
import { io } from 'socket.io-client';
import { RobotStatus } from '@app/constants/types/robot-status.type';
import { RobotDataService } from '@app/services/robot-data.service';
import { environment } from '@environments/environment';

/** The robot states defined in docs/api-contract.md, as the robot sends them. */
type ContractState = 'IDLE' | 'MOVING' | 'IDENTIFYING' | 'RETURNING' | 'ERROR' | 'OFFLINE';

interface StateUpdate {
  id: string;
  state: ContractState;
}

/**
 * The contract's six states mapped onto the four a robot card can show.
 * Keeping the translation here is what lets the robot stay unaware of what a
 * card looks like, and the cards stay unaware of the contract.
 */
const STATUS_FOR_STATE = new Map<ContractState, RobotStatus>([
  ['IDLE', 'online'],
  ['MOVING', 'mission'],
  ['IDENTIFYING', 'online'],
  ['RETURNING', 'mission'],
  ['ERROR', 'maintenance'],
  ['OFFLINE', 'offline'],
]);

/**
 * Keeps the dashboard in step with what the robots are actually doing.
 *
 * Each robot's node_controller reports its state to the backend, which relays
 * it to every dashboard as a `state_update`. This service is the single
 * listener for the whole application: it is provided in root, created by the
 * first page that injects it, and its connection then lives as long as the tab
 * does. Nothing is sent from here - commands still go out over HTTP.
 */
@Injectable({ providedIn: 'root' })
export class RobotSocketService {
  private readonly robotData = inject(RobotDataService);
  private readonly socket = io(environment.socketUrl);

  constructor() {
    this.socket.on('state_update', (update: StateUpdate) => {
      const status = STATUS_FOR_STATE.get(update.state);
      // A state the dashboard does not know about is dropped rather than shown
      // as something it is not.
      if (status !== undefined) {
        this.robotData.setStatus(update.id, status);
      }
    });
  }
}
