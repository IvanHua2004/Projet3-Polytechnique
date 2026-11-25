export enum SocketEvent {
  StateUpdate = 'state_update',
  MapUpdate = 'map_update',
  RobotPositions = 'robot_positions',
  BatteryUpdate = 'battery_update',
}

export enum ApiEndpoint {
  Robots = '/robots',
  MissionStart = '/mission/start',
  MissionStop = '/mission/stop',
  Missions = '/missions',
  MissionReturnHome = '/mission/return-to-base',
  BatteryThreshold = '/config/battery-threshold',
}
