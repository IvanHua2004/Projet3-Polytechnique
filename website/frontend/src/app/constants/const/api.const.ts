export enum SocketEvent {
  StateUpdate = 'state_update',
  MapUpdate = 'map_update',
  RobotPositions = 'robot_positions',
  BatteryUpdate = 'battery_update',
  ObstaclesUpdate = 'obstacles_update',
  MissionsUpdate = 'missions_update',
  TrajectoryUpdate = 'trajectory_update',
  SafetyAlert = 'safety_alert',
  SemanticObjectsUpdate = 'semantic_objects_update',
}

export enum ApiEndpoint {
  Robots = '/robots',
  MissionStart = '/mission/start',
  MissionStop = '/mission/stop',
  Missions = '/missions',
  MissionAnalysis = '/missions/analysis',
  MissionReturnHome = '/mission/return-to-base',
  Obstacles = '/obstacles',
  Alerts = '/alerts',
  SemanticObjects = '/semantic-objects',
}
