export enum SocketEvent {
  StateUpdate = 'state_update',
  MapUpdate = 'map_update',
  RobotPositions = 'robot_positions',
  BatteryUpdate = 'battery_update',
  ObstaclesUpdate = 'obstacles_update',
  MissionsUpdate = 'missions_update',
  TrajectoryUpdate = 'trajectory_update',
  SafetyAlert = 'safety_alert',
  CommandProgress = 'command_progress',
  GeofenceUpdate = 'geofence_update',
  SemanticObjectsUpdate = 'semantic_objects_update',
}

export enum ApiEndpoint {
  Robots = '/robots',
  MissionStart = '/mission/start',
  MissionStop = '/mission/stop',
  Missions = '/missions',
  MissionAnalysis = '/missions/analysis',
  MissionReturnHome = '/mission/return-to-base',
  BatteryThreshold = '/config/battery-threshold',
  Obstacles = '/obstacles',
  Alerts = '/alerts',
  CommandInterpret = '/command/interpret',
  CommandExecute = '/command/execute',
  Geofence = '/geofence',
  SemanticObjects = '/semantic-objects',
}
