# Hazard that made the robot stop on its own, whatever was commanding it.
# Published once when the stop begins.
string robot_id

# Cause:
# Drop too deep to step down, in the robot's way.
uint8 CLIFF=0
# The depth camera watching for drops went silent; the robot is held still.
uint8 SENSOR_SILENT=1
# The robot fell over and is in maintenance (ERROR).
uint8 FALLEN=2

uint8 cause 0

# Detection time, on the robot's clock.
builtin_interfaces/Time stamp

# Distance from the robot's centre to the hazard along its motion (m); 0 when
# not applicable.
float32 distance

# Hazard position in the shared map frame (m): the drop's edge, or where the
# robot fell. Valid only when has_position.
bool has_position
float64 x
float64 y
