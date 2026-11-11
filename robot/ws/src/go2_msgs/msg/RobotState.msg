string robot_id

# State of the robot, one of the following values:
uint8 IDLE=0
uint8 EXPLORING=1
uint8 RETURNING=2
uint8 ERROR=3
uint8 IDENTIFYING=4
uint8 STARTING=5
uint8 NOT_READY=6

uint8 state 0

# Battery level in percent, range [0.0, 100.0]
float32 battery_percent

geometry_msgs/Pose pose
bool has_pose

<<<<<<< HEAD
# Distance travelled in metres since the last mission start
float32 mission_distance
=======
# Distance to the configured home position, in metres.
float32 distance_to_home
>>>>>>> 3ceef531887ddb7d19cf852d55ad6b6f247a51c7
