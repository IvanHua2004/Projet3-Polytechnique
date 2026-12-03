import { Injectable, inject, signal } from '@angular/core';
import { io } from 'socket.io-client';
import { SocketEvent } from '@app/constants/const/api.const';
import { STATUS_FOR_STATE } from '@app/constants/const/robot.const';
import { MapUpdate } from '@app/constants/interfaces/map-update.interface';
import { Obstacle } from '@app/constants/interfaces/obstacle.interface';
import { PatrolSnapshot } from '@app/constants/interfaces/patrol.interface';
import { RobotPosition } from '@app/constants/interfaces/robot-position.interface';
import { SafetyAlert } from '@app/constants/interfaces/safety-alert.interface';
import { SemanticObject } from '@app/constants/interfaces/semantic-object.interface';
import { BatteryUpdate } from '@app/constants/interfaces/battery-update.interface';
import { SlopeUpdate } from '@app/constants/interfaces/slope-update.interface';
import { CommandProgress } from '@app/constants/interfaces/command.interface';
import { DebugLogUpdate } from '@app/constants/interfaces/debug-log.interface';
import { CommandService } from '@app/services/command.service';
import { GeofenceUpdate } from '@app/constants/interfaces/geofence.interface';
import { StateUpdate } from '@app/constants/interfaces/state-update.interface';
import { TrajectoryUpdate } from '@app/constants/interfaces/trajectory.interface';
import { GeofenceService } from '@app/services/geofence.service';
import { MapDataService } from '@app/services/map-data.service';
import { MissionHistoryService } from '@app/services/mission-history.service';
import { ObstacleService } from '@app/services/obstacle.service';
import { PatrolService } from '@app/services/patrol.service';
import { RobotDataService } from '@app/services/robot-data.service';
import { SemanticObjectService } from '@app/services/semantic-object.service';
import { SimulationService } from '@app/services/simulation.service';
import { TrajectoryService } from '@app/services/trajectory.service';
import { SafetyAlertService } from '@app/services/safety-alert.service';
import { environment } from '@environments/environment';

@Injectable({ providedIn: 'root' })
export class RobotSocketService {
  private readonly robotData = inject(RobotDataService);
  private readonly mapData = inject(MapDataService);
  private readonly obstacleData = inject(ObstacleService);
  private readonly missionHistory = inject(MissionHistoryService);
  private readonly semanticObjectData = inject(SemanticObjectService);
  private readonly trajectoryData = inject(TrajectoryService);
  private readonly safetyAlerts = inject(SafetyAlertService);
  private readonly patrolData = inject(PatrolService);
  private readonly commandData = inject(CommandService);
  private readonly geofence = inject(GeofenceService);
  private readonly simulation = inject(SimulationService);
  private readonly socket = io(environment.socketUrl);
  private readonly isConnected = signal(false);

  readonly connected = this.isConnected.asReadonly();

  constructor() {
    this.socket.on('connect', () => this.isConnected.set(true));
    this.socket.on('disconnect', () => this.isConnected.set(false));
    // Updates sent while the link was down are lost: fetch the whole fleet again, and the alerts missed.
    this.socket.io.on('reconnect', () => {
      this.robotData.reload();
      this.safetyAlerts.catchUp();
      this.patrolData.reload();
      // The open mission's log and its 1 Hz readings, which missed the rounds sent meanwhile.
      this.missionHistory.notifyChanged();
    });

    this.socket.on(SocketEvent.StateUpdate, (update: StateUpdate) => {
      const status = STATUS_FOR_STATE.get(update.state);
      if (status !== undefined) {
        this.robotData.setStatus(update.id, status);
      }
    });
    this.socket.on(SocketEvent.MapUpdate, (map: MapUpdate) => this.mapData.setMap(map));
    this.socket.on(SocketEvent.RobotPositions, (positions: RobotPosition[]) =>
      this.robotData.setPositions(positions),
    );

    this.socket.on(SocketEvent.BatteryUpdate, (update: BatteryUpdate) => {
      this.robotData.setBattery(update.id, update.battery);
    });
    this.socket.on(SocketEvent.ObstaclesUpdate, (obstacles: Obstacle[]) =>
      this.obstacleData.set(obstacles),
    );
    // A patrol ends when its robots are all back to idle, which closes its mission.
    this.socket.on(SocketEvent.MissionsUpdate, () => {
      this.missionHistory.notifyChanged();
      this.patrolData.reload();
    });
    this.socket.on(SocketEvent.PatrolSnapshot, (snapshot: PatrolSnapshot) =>
      this.patrolData.addSnapshot(snapshot),
    );
    this.socket.on(SocketEvent.TrajectoryUpdate, (trajectory: TrajectoryUpdate) =>
      this.trajectoryData.update(trajectory),
    );
    this.socket.on(SocketEvent.SafetyAlert, (alert: SafetyAlert) => this.safetyAlerts.raise(alert));
    this.socket.on(SocketEvent.CommandProgress, (progress: CommandProgress) =>
      this.commandData.update(progress),
    );
    this.socket.on(SocketEvent.GeofenceUpdate, (update: GeofenceUpdate) =>
      this.geofence.set(update.zone),
    );
    this.socket.on(SocketEvent.SlopeUpdate, (update: SlopeUpdate) =>
      this.robotData.setSlope(update.id, update.slope),
    );
    this.socket.on(SocketEvent.SemanticObjectsUpdate, (objects: SemanticObject[]) =>
      this.semanticObjectData.set(objects ?? []),
    );
    this.socket.on(SocketEvent.SimulationReset, () => this.simulation.forgetWorld());
    this.socket.on(SocketEvent.DebugLogUpdate, (rounds: DebugLogUpdate[]) =>
      this.missionHistory.addDebugRounds(rounds),
    );
  }
}
