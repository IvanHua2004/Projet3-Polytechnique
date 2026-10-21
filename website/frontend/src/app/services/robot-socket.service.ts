import { Injectable, inject } from '@angular/core';
import { io } from 'socket.io-client';
import { SocketEvent } from '@app/constants/const/api.const';
import { STATUS_FOR_STATE } from '@app/constants/const/robot.const';
import { BatteryUpdate } from '@app/constants/interfaces/battery-update.interface';
import { StateUpdate } from '@app/constants/interfaces/state-update.interface';
import { RobotDataService } from '@app/services/robot-data.service';
import { environment } from '@environments/environment';

@Injectable({ providedIn: 'root' })
export class RobotSocketService {
  private readonly robotData = inject(RobotDataService);
  private readonly socket = io(environment.socketUrl);

  constructor() {
    this.socket.on(SocketEvent.StateUpdate, (update: StateUpdate) => {
      const status = STATUS_FOR_STATE.get(update.state);
      if (status !== undefined) {
        this.robotData.setStatus(update.id, status);
      }
    });

    this.socket.on(SocketEvent.BatteryUpdate, (update: BatteryUpdate) => {
      this.robotData.setBattery(update.id, update.battery);
    });
  }
}
