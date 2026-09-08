# Sourced, never executed. Sets up ROS and the workspace overlay.
#
# This is pulled in from three places, because no single one covers every way
# of getting a shell in this container:
#   - entrypoint.sh          for `docker compose run` and the container command
#   - /etc/profile.d/10-ros.sh   for login shells, `bash -lc ...`
#   - ~/.bashrc              for `docker compose exec robot bash`
#
# `docker compose exec` does not run the entrypoint, so the entrypoint alone is
# not enough.

if [ -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]; then
  . "/opt/ros/${ROS_DISTRO}/setup.bash"
fi

if [ -f /home/ws/install/setup.bash ]; then
  . /home/ws/install/setup.bash
fi
