# A hazard that made the robot stop on its own, whatever was driving it.
# Published once when the stop begins, not for as long as it lasts.
string robot_id

# What was detected, one of the following values:
# The ground ends in a drop too deep to step down, in the robot's way.
uint8 CLIFF=0
# The depth camera that watches for drops has gone quiet: the robot will not
# walk where it cannot look.
uint8 SENSOR_SILENT=1
# The robot has fallen over and is in maintenance (ERROR).
uint8 FALLEN=2

uint8 cause 0

# When it was detected, on the robot's clock.
builtin_interfaces/Time stamp

# From the robot's centre to the hazard along its motion, in metres. Zero when
# the cause has no distance.
float32 distance

# Where the hazard is, in the shared map frame, in metres: the edge of the
# drop, or where the robot fell. Only when has_position.
bool has_position
float64 x
float64 y
