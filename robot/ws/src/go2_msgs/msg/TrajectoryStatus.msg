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
