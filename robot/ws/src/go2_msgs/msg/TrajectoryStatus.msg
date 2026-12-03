string robot_id

uint8 IDLE=0
uint8 RUNNING=1
uint8 SUCCEEDED=2
uint8 BLOCKED=3
uint8 CANCELED=4

uint8 status 0

uint32 current_waypoint
uint32 waypoint_count
geometry_msgs/Point[] waypoints
string message

# A patrol (R.F.29) loops over its waypoints until stopped; lap counts from 1.
# Both stay false and 0 for a one-way trajectory.
bool patrol
uint32 lap
