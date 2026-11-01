export enum SocketEvent {
  StateUpdate = 'state_update',
  MapUpdate = 'map_update',
  RobotPositions = 'robot_positions',
}

export enum ApiEndpoint {
  Robots = '/robots',
  MissionStart = '/mission/start',
  MissionStop = '/mission/stop',
}
