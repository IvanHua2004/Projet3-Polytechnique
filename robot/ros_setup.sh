# Sourced, never executed.

if [ -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]; then
  . "/opt/ros/${ROS_DISTRO}/setup.bash"
fi

if [ -f /home/ws/install/setup.bash ]; then
  . /home/ws/install/setup.bash
fi
