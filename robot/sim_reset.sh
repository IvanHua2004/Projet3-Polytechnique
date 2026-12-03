#!/usr/bin/env bash
# Run by the `reset` service, which shares the robot container's PID namespace.
# Keeps PID 1 (docker-init), the container's main process (its oldest child;
# killing it stops the container) and shells, so open `exec` terminals survive.
# The dashboard's button runs it inside the container, with --random to relaunch
# on a new random world, or --tunnels on the course's world of hills and a drop.
set -u

relaunch=USR2
case "${1:-}" in
  --random) relaunch=RTMIN ;;
  --tunnels) relaunch=RTMIN+1 ;;
esac

main=$(ps -o pid= --ppid 1 --sort=start_time | head -n 1 | tr -d ' ')

supervised=0
if ps -o args= -p "$main" | grep -q sim_supervisor; then
  supervised=1
  kill -USR1 "$main"
fi

targets() {
  ps -eo pid=,stat=,comm= | while read -r pid stat comm; do
    [ "$pid" = "1" ] && continue
    [ "$pid" = "$main" ] && continue
    [ "$pid" = "$$" ] && continue
    case "$stat" in Z*) continue ;; esac
    case "$comm" in bash | sh | ps) continue ;; esac
    echo "$pid"
  done
}

pids=$(targets)
if [ -n "$pids" ]; then
  echo "reset: stopping $(echo "$pids" | wc -l) processes"
  # shellcheck disable=SC2086
  kill -TERM $pids 2>/dev/null
  for _ in 1 2 3 4 5; do
    sleep 1
    [ -z "$(targets)" ] && break
  done

  left=$(targets)
  if [ -n "$left" ]; then
    echo "reset: $(echo "$left" | wc -l) ignored SIGTERM, sending SIGKILL"
    # shellcheck disable=SC2086
    kill -KILL $left 2>/dev/null
    sleep 1
  fi
else
  echo "reset: nothing running"
fi

echo "reset: gz sim processes left: $(pgrep -c -f 'gz sim' || true)"

if [ "$supervised" = 1 ]; then
  kill -"$relaunch" "$main"
  echo "reset: relaunching, follow it with: docker compose logs -f robot"
else
  echo "reset: dev container, relaunch by hand in terminal 1"
fi
