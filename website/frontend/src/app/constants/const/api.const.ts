export enum SocketEvent {
  StateUpdate = 'state_update',
  BatteryUpdate = 'battery_update',
}

export enum ApiEndpoint {
  Robots = '/robots',
  MissionStart = '/mission/start',
  MissionStop = '/mission/stop',
  MissionReturnHome = '/mission/return-to-base',
}
