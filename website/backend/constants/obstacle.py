SPAWN_OBSTACLE_SERVICE = "/spawn_obstacle"
SPAWN_OBSTACLE_TYPE = "go2_msgs/srv/SpawnObstacle"
REMOVE_OBSTACLE_SERVICE = "/remove_obstacle"
REMOVE_OBSTACLE_TYPE = "go2_msgs/srv/RemoveObstacle"
# Creating a model can take Gazebo a few seconds while two robots walk.
OBSTACLE_SERVICE_TIMEOUT_SEC = 15.0

BOX_SHAPE = "box"
CYLINDER_SHAPE = "cylinder"
SHAPES = (BOX_SHAPE, CYLINDER_SHAPE)
DEFAULT_SHAPE = BOX_SHAPE
DEFAULT_COLOR = "#e6661a"
DEFAULT_SIZE_M = 0.5
DEFAULT_HEIGHT_M = 1.0
SIZE_RANGE_M = (0.2, 2.0)
# The lidar sees nothing under 0.30 m.
HEIGHT_RANGE_M = (0.3, 2.0)
