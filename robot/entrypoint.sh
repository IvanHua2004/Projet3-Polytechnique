#!/usr/bin/env bash
# Entrypoint for `docker compose run` and for the container's own command.
#
# Note that `docker compose exec` does NOT run this. Shells opened that way get
# their environment from ~/.bashrc or /etc/profile.d instead, both of which
# source the same script.
set -e

# shellcheck source=ros_setup.sh
source /etc/ros_setup.sh

# Seed one random world at container start, so there is always one available
# (R.C.3). Regenerate on demand with `ros2 launch ... randomize:=true`, which is
# what makes two successive generations comparable without a container restart.
#
# On a fresh clone the container starts before anyone has run `colcon build`, so
# the package will not be found on that first boot. Warn and carry on; a
# container that refuses to start over a missing test world would be far worse
# than one without a generated world in it.
# Note the `if`: `set -e` is on, and a plain `prefix=$(failing command)` takes
# the substitution's exit status, so the assignment alone would kill the
# container before this guard ever ran. Using it as a condition exempts it.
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
