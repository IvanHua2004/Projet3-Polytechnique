#!/usr/bin/env bash
# Main process of the robot container in the full system: runs "$@" (the
# launch) and relaunches it when `docker compose run --rm reset` asks. USR1
# means "the launch is about to be killed, stay up", USR2 "everything is dead,
# relaunch", RTMIN "everything is dead, relaunch on a new random world". Any
# other exit of the launch ends the container, as before.
set -u

# Tells the launch's reset_simulation node that a reset will be relaunched.
export SIM_SUPERVISED=1

hold=0
go=0
random=0
child=
trap 'hold=1' USR1
trap 'go=1' USR2
trap 'random=1; go=1' RTMIN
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
  if [ "$random" = 1 ]; then
    random=0
    # A seed or a world in LAUNCH_ARGS would bring the same map back.
    launch=()
    for argument in "$@"; do
      case "$argument" in seed:=* | randomize:=*) ;; *) launch+=("$argument") ;; esac
    done
    set -- "${launch[@]}" randomize:=true
  fi
  echo "sim_supervisor: relaunching"
done
