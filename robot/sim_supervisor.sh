#!/usr/bin/env bash
# Main process of the robot container in the full system: runs "$@" (the
# launch) and relaunches it when `docker compose run --rm reset` asks. USR1
# means "the launch is about to be killed, stay up", USR2 "everything is dead,
# relaunch", RTMIN "everything is dead, relaunch on a new random world", RTMIN+1
# the same on tunnels.sdf, the course's world of hills and a drop. Any other exit
# of the launch ends the container, as before.
set -u

TUNNELS_WORLD=/home/ws/src/go2_sim_world/worlds/tunnels.sdf
# The tunnels' entrance, where README.md spawns the robots.
TUNNELS_SPAWN=(world_init_x:=-8.8 world_init_y:=14.4)

# Tells the launch's reset_simulation node that a reset will be relaunched.
export SIM_SUPERVISED=1

hold=0
go=0
world=
child=
trap 'hold=1' USR1
trap 'go=1' USR2
trap 'world=random; go=1' RTMIN
trap 'world=tunnels; go=1' RTMIN+1
trap 'hold=0; [ -n "$child" ] && kill -INT "$child" 2>/dev/null' TERM INT

# `read -t` on a fifo is a sleep that spawns no process, so `reset` never
# mistakes it for a leftover node.
fifo=$(mktemp -u)
mkfifo "$fifo"
exec 3<>"$fifo"
rm -f "$fifo"

while :; do
  "$@" &
  child=$!
  status=0
  while kill -0 "$child" 2>/dev/null; do
    wait "$child"
    status=$?
  done
  child=
  [ "$hold" = 1 ] || exit "$status"
  until [ "$go" = 1 ]; do read -r -t 0.5 -u 3 || true; done
  hold=0
  go=0
  if [ -n "$world" ]; then
    # A seed or a world in LAUNCH_ARGS would bring the same map back, and a
    # spawn belongs to the world it was chosen for.
    launch=()
    for argument in "$@"; do
      case "$argument" in
        seed:=* | randomize:=* | world:=* | world_init_x:=* | world_init_y:=*) ;;
        *) launch+=("$argument") ;;
      esac
    done
    case "$world" in
      random) set -- "${launch[@]}" randomize:=true ;;
      tunnels) set -- "${launch[@]}" "world:=$TUNNELS_WORLD" "${TUNNELS_SPAWN[@]}" ;;
    esac
    world=
  fi
  echo "sim_supervisor: relaunching"
done
