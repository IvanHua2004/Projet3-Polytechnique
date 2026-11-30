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

# The go2_sim_world models the dashboard can place, objects of interest and
# look-alikes, with the diameter of the disc each stands in (its collision
# footprint, as the bridge's model_reach finds it): the path planner keeps
# clear of that disc.
MODEL_FOOTPRINTS_M = {
    "fire_extinguisher": 0.16,
    "fire_extinguisher_large": 0.22,
    "construction_cone": 0.5,
    "construction_cone_small": 0.36,
    "cardboard_box": 1.28,
    "cardboard_box_cube": 0.71,
    "cardboard_box_tall": 0.78,
    "chair_wood": 0.64,
    "chair_red": 0.64,
    "traffic_barrel": 0.56,
    "trash_bin": 0.46,
}
