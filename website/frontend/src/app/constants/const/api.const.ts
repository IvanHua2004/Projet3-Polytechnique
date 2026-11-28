export enum SocketEvent {
  StateUpdate = 'state_update',
  MapUpdate = 'map_update',
  RobotPositions = 'robot_positions',
  BatteryUpdate = 'battery_update',
  ObstaclesUpdate = 'obstacles_update',
  MissionsUpdate = 'missions_update',
  TrajectoryUpdate = 'trajectory_update',
  SemanticObjectsUpdate = 'semantic_objects_update',
  SafetyAlert = 'safety_alert',
  GeofenceUpdate = 'geofence_update',
}

export enum ApiEndpoint {
  Robots = '/robots',
  RobotIdentifySuffix = '/identify',
  RobotReturnHomeSuffix = '/return_home',
  MissionStart = '/mission/start',
  MissionStop = '/mission/stop',
  Missions = '/missions',
  MissionAnalysis = '/missions/analysis',
  MissionReturnHome = '/mission/return-to-base',
  Obstacles = '/obstacles',
  SemanticObjects = '/semantic-objects',
  BatteryThreshold = '/config/battery-threshold',
  Alerts = '/alerts',
  Geofence = '/geofence',
}
