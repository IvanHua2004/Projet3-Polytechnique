#!/usr/bin/env bash
# Entrypoint for `docker compose run` and for the container's own command.
set -e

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
