# Photo a patrolling robot took at one of its checkpoints (R.F.29), once it
# had stood still there for its whole pause.
string robot_id

# Index of the checkpoint in the patrol, from 0, and how many there are.
uint32 checkpoint
uint32 checkpoint_count
# Lap the photo belongs to, from 1.
uint32 lap

# Where the checkpoint is, in the shared map frame (m).
geometry_msgs/Point position

# When the photo was taken, on the robot's clock.
builtin_interfaces/Time stamp

# False when the camera sent nothing during the pause: the robot carries on
# with its patrol rather than wait for it.
bool has_image
sensor_msgs/Image image
