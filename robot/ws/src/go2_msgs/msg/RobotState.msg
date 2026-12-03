string robot_id

# State of the robot, one of the following values:
uint8 IDLE=0
uint8 EXPLORING=1
uint8 RETURNING=2
uint8 ERROR=3
uint8 IDENTIFYING=4
uint8 STARTING=5
uint8 NOT_READY=6
uint8 NAVIGATING=7

uint8 state 0

# Battery level in percent, range [0.0, 100.0]
float32 battery_percent

geometry_msgs/Pose pose
bool has_pose

# Distance travelled in metres since the last mission start
float32 mission_distance

# Distance to the configured home position, in metres.
float32 distance_to_home
# Why the robot is in its state, when it is ERROR: what made it stop working
# (a fall, a failed return home). Empty otherwise.
string reason

uint8 SLOPE_FLAT=0
uint8 SLOPE_UP=1
uint8 SLOPE_DOWN=2
uint8 slope 0
