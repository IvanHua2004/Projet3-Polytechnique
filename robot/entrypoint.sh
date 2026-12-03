#!/usr/bin/env bash
# Entrypoint for `docker compose run` and for the container's own command.
set -e

# The workspace outlives the image, and make compares dates: the headers of a
# newer package keep their older packaging date, so nothing gets recompiled, and
# a plugin built against the old ones breaks at run time (the leg controller:
# `map::at`). Before the setup below, which would source the deleted overlay.
drop_stale_build() {
  local stamp=/home/ws/.ros_packages current
  current="$(dpkg-query -W "ros-${ROS_DISTRO}-*" | sort)"
  if [ -f "$stamp" ] && [ "$(cat "$stamp")" = "$current" ]; then
    return 0
  fi
  if [ -d /home/ws/build ] || [ -d /home/ws/install ]; then
    echo "entrypoint: the image's ROS packages changed, deleting build/ and install/" >&2
    rm -rf /home/ws/build /home/ws/install || return 1
  fi
  printf '%s\n' "$current" > "$stamp"
}
drop_stale_build \
  || echo "entrypoint: could not delete a stale build, run rm -rf build install" >&2

# shellcheck source=ros_setup.sh
source /etc/ros_setup.sh

# Seed one random world at container start, so there is always one available (R.C.3).
if prefix="$(ros2 pkg prefix go2_sim_world 2>/dev/null)"; then
  generator="${prefix}/lib/go2_sim_world/generate_world.py"
  if [ -x "$generator" ]; then
    "$generator" --output /home/ws/worlds_generated/generated.sdf \
      || echo "entrypoint: world generation failed, continuing" >&2
  fi
else
  echo "entrypoint: go2_sim_world not built yet, skipping world generation" >&2
fi

exec "$@"
