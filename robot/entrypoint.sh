#!/usr/bin/env bash
# Entrypoint for `docker compose run` and for the container's own command.
#
# Note that `docker compose exec` does NOT run this. Shells opened that way get
# their environment from ~/.bashrc or /etc/profile.d instead, both of which
# source the same script.
set -e

# shellcheck source=ros_setup.sh
source /etc/ros_setup.sh

exec "$@"
