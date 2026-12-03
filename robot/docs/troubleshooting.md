# Troubleshooting


| Problem | Fix |
|---|---|
| RViz or Gazebo cannot connect to the display | The container holds an old session's X cookie. Run `docker compose up -d` on the host to recreate it, or `xhost +local:` |
| A robot ends its exploration early, back to idle, while frontiers remain | Ten exploration goals failed in a row. If its `controller_server` logs "extrapolation into the future" from `go2_N/map` to `go2_N/odom`, its SLAM's `map->odom` came late: raise `transform_timeout` in `go2_nav/config/slam_toolbox.yaml` |
| A robot stays "Pas prêt" on the website long after launch | Its Nav2 aborted its bringup ("Failed to bring up all requested nodes"), on a machine overloaded at startup. The state manager returns the nodes that bringup reached to unconfigured and starts it again, up to `nav2_restart_limit` times (5); its log says `Nav2 aborted its bringup, starting it again`. If it gives up, relaunch, and raise `nav_startup_delay_sec` (first robot) or `nav_stagger_sec` (the next ones). If its global costmap waited for `go2_N/map`, its SLAM never came up: `lifecycle_manager_slam` gives up when `slam_toolbox` answers late (`failed to send response to /go2_N/slam_toolbox/get_state (timeout)`, then "Aborting bringup"). The state manager configures or activates a SLAM still stuck after `slam_stuck_delay` (20 s) and logs `its bringup was aborted`; by hand, `ros2 lifecycle set /go2_N/slam_toolbox activate` |
| Same, and the log says `joint_group_effort_controller` failed to configure, `Original error: map::at` | The leg controller plugin was built against an older image. The entrypoint deletes such a build at container start; to do it by hand, `rm -rf build install` in `ws` and restart the robot container, as `docker compose run --rm reset` does not rebuild |
| The website shows no robot, and `curl localhost:8080/api/robots` answers 502 | The backend stopped. `docker compose logs backend` at the repository root says why |
| `docker compose up` says the container name `/go2_robot` is already in use | The development container (`robot/`) and the whole system (repository root) are the same container. `docker compose down` in the other directory first |
| Files in `ws/build` are owned by root | Create `robot/.env` as shown in setup, rebuild, then `sudo chown -R $USER:$USER ws` |
| `ros2: command not found` in a container shell | You are in a shell that skipped the setup scripts. Use `docker compose exec robot bash` |
| `/clock` publishes but `/joint_states`, `/imu/data` and `/odom` are silent | Two simulations running at once. `pgrep -c -f "gz sim"` should be 1. Run `docker compose restart robot` and relaunch. See "Ctrl-C does not always kill everything" in the [README](../README.md#ctrl-c-does-not-always-kill-everything) |
| Robot ignores teleop, everything else looks correct | Same as above, or the robot has fallen over. Check body height: `ros2 topic echo /odom/ground_truth --once`. Roughly 0.24 is standing, 0.10 is on its side or back |
| Gazebo not responding, `create` repeats "Requesting list of world names" then times out | Gazebo transport discovery. Check `GZ_IP=127.0.0.1` is set: `docker compose exec robot env \| grep GZ_IP`. See [A note on Gazebo transport](#a-note-on-gazebo-transport) |
| Gazebo window is black | Software rendering. Check `docker compose exec robot glxinfo -B \| grep "OpenGL renderer"`. If it says `llvmpipe`, see [Rendering and performance](#rendering-and-performance) |
| `glxinfo` says `llvmpipe` even with the GPU override on | `RENDER_GID` in `.env` is wrong for this machine. Re-run the setup snippet, then `docker compose up -d --force-recreate` |
| Gazebo exits at once with a render engine error | Check `LIBGL_ALWAYS_SOFTWARE` is really set: `docker compose exec robot env \| grep -i gl` |
| The Gazebo window will not open, with a Qt error | No display reachable. Use `gui:=false` rather than unsetting `DISPLAY` |
| The Gazebo window closes by itself, often just after a model is removed | Gazebo's renderer crashed (a segfault in `Ogre::RenderQueue`). The window runs in its own process and reopens within seconds; the simulation and its obstacles carry on |
| `MESA-LOADER` or `libEGL` warnings on stderr | Normal under software rendering, not the cause of a failure |
| Your new launch file or config is "not found" | Missing `install(DIRECTORY ...)` in that package's `CMakeLists.txt` |
| Builds for you, fails on a clean checkout | A dependency is missing from `package.xml` or `find_package` |
| Confusing CMake errors after a refactor | `rm -rf build install log` and rebuild |
| `colcon test` says failed but not why | Run `colcon test-result --verbose` |
| `ros2 control list_controllers` is empty or inactive | Gazebo started too slowly. Raise the `TimerAction` periods in `go2_bringup/launch/robot.launch.py`. Under a namespace, point the check at the right manager: `-c /go2_1/controller_manager` |
| The robot collapses instead of standing | The effort controller did not activate. Same fix as above |
| Nav2 reports a valid path but the robot does not move | Something in the `cmd_vel` chain is misconfigured; see "How the pieces fit together" in the [README](../README.md#how-the-pieces-fit-together). Check each topic with `ros2 topic hz` |
| `nav.launch.py` aborts with "Failed to bring up all requested nodes" and AMCL repeats "Please set the initial pose" | AMCL has no pose, so nothing publishes `map`->`odom` and the global costmap cannot activate. Confirm `set_initial_pose: true` is in the `amcl` section of `nav2_params.yaml` |
| Goal returns `error_code 208` (`NO_VALID_PATH`) from the middle of an open room | Isolated occupied cells in the SLAM map, each inflated into a 0.35 m disc. Check `min_height` in `pointcloud_to_laserscan.yaml` is 0.30, not 0.10 |
| Goal returns `error_code 205` (`START_OCCUPIED`) and repeats forever, or an exploring robot stands still, upright | The robot's centre is within 0.35 m of a wall. The escape recovery should drive it out: look for `Escaping` in the behavior_server log, and check `default_nav_to_pose_bt_xml` points at `go2_nav`'s tree. Or a recovery has just cleared the global costmap and the static layer has not repopulated it yet. See [the escape recovery](navigation.md#when-a-goal-fails) |
| Robot reaches the goal position but the action never succeeds, then ignores every goal afterwards | The goal checker is still gating on heading. `yaw_goal_tolerance` must be >= pi |
| A new obstacle appears and the robot stops in front of it, creeps, then turns | A costmap lost its `velodyne` source, or `inflation_radius` dropped below 1.0. `ros2 param get /global_costmap/global_costmap obstacle_layer.observation_sources` should say `scan velodyne`. See [obstacles](navigation.md#obstacles-that-appear-during-a-mission) |
| Robot falls over seconds after the first goal | It was driven before CHAMP had settled into a stable stand. Wait until `/odom/ground_truth` shows z ~0.24 and tilt under 5 degrees for a few seconds |
| Walking robots fall at random, several at the same moment, mostly onto their backs | The leg controllers were running on `/clock`, and the clock bridge stalled. `go2_controller` fixes it; rebuild it and check `ros_control.yaml` still names `go2_controller/SerializedJointTrajectoryController`. Why: [multi-robot](multi-robot.md#why-the-leg-controller-is-not-the-stock-one) |
| A robot stands still in a narrow spot, its logs repeating `Robot to approach`, `Failed to make progress`, spin `Exceeded time allowance` | The collision monitor's zone holds a wall, and `approach` then refuses every command. Check `ros2 topic echo /go2_1/collision_monitor_state`, and that the zone reaches past 0.30 m only in the direction of travel (why: the comment above `SafetyZone` in `nav2_params.yaml`) |
| Robot navigates for a while, then everything downstream goes strange at once | Check it is not on its back: `ros2 topic echo /odom/ground_truth --once`. Upside down, the Velodyne sees sky and floor, so `/scan`, the map and the planner all fail together and none of them is the cause |
| `map_saver_cli` ends with `Failed to spin map subscription` | No map arrived within `save_map_timeout` (2 s by default). Pass `--ros-args -p save_map_timeout:=10.0`, and `-t /go2_1/map` when saving a single robot's SLAM map instead of `map_merger`'s `/map`. See [saving a map](mapping.md#how) |
| A freshly saved map is "not found" through `$(find-pkg-share go2_nav)` | `--symlink-install` only links files that existed at build time. Run `colcon build --packages-select go2_nav` |
| `pgrep -c -f "gz sim"` reports processes but nothing is running | Zombies left by a previous launch. `ps -eo pid,stat,comm` shows them as `Z`. Fixed by `init: true` in `docker-compose.yml`, which needs the container recreated to take effect |
| `docker compose stop` or `restart` says "permission denied" | Snap Docker's AppArmor profile went stale, usually after a kernel change. `sudo snap restart docker` reloads it and fixes it outright. See [the note below](#a-note-on-snap-docker-and-permission-denied) |
| The container exits immediately with code 1 and no logs at all | Something in `entrypoint.sh` failed under `set -e`. A plain `var=$(failing command)` is enough: the assignment takes the substitution's exit status. Use the command as an `if` condition instead |
| An edit to `entrypoint.sh` or `ros_setup.sh` seems to have no effect | Both are `COPY`ed into the image, not bind-mounted. `docker compose up -d` reuses the existing image; you need `docker compose build` first |
| `worlds_generated/` is empty after starting the container | The workspace was not built when the entrypoint ran. Build it, then `ros2 run go2_sim_world generate_world.py`, or just pass `randomize:=true` at launch |
| A package stops configuring with `Could not find a package configuration file provided by "ament_cmake_flake8"` | The image lost a linter. They are installed by name in the Dockerfile precisely so this does not happen; rebuild the image; do not edit the CMakeLists |
| A node in a namespace behaves as if its parameter file were empty | A bare node-name key does not match a namespaced node. Check the file starts with `/**/`, and confirm with `ros2 param get /go2_1/<node> <param>` |
| `/go2_1/odom` is silent while `/go2_1/odom/raw` publishes | The EKF got none of its parameters, so it has no inputs. Same wildcard cause as the row above |
| Two robots move together when only one is driven | The `cmd_vel` remap is absolute somewhere, so it stopped matching under the namespace. Check `ros2 topic echo /go2_2/cmd_vel` while driving go2_1 |
| Sensor data exists but nothing can transform it | `gz_frame_id` and `frame_prefix` disagree. Compare `ros2 topic echo /go2_1/velodyne_points/points --once --field header` against `ros2 run tf2_tools view_frames` |
| Two robots, one sensor stream | A Gazebo topic in the xacro is missing its prefix. `gz topic -l` shows the real names; each robot must have its own |
| One robot works, the next one hangs on `Waiting for service controller_server/get_state...`, spawners cannot reach `list_controllers`, or `ros2 node list` shows a different partial graph each time | DDS discovery capped at 32 processes. Check `docker compose exec robot env \| grep -E 'DISCOVERY_RANGE\|FASTRTPS'` shows `SYSTEM_DEFAULT` and `/etc/fastdds/localhost.xml`. See [A note on ROS discovery](#a-note-on-ros-discovery) |
| The Gazebo window shows one robot fewer than `gz model --list` | A robot spawned while the window was still loading never appears in it, although the server simulates it. Close the window and reopen it. `exploration.launch.py` and `multi_robot.launch.py` now open the window only once every robot is in the world (`gui_wait_for_models` in `world.launch.py`) |
| The second robot never spawns | Gazebo refuses a duplicate model name. `robot_name` follows the namespace, so give the two robots different namespaces |
| RViz draws the robots on top of each other while Gazebo shows them apart | Each SLAM puts its map origin at its robot's start. Check `ros2 run tf2_ros tf2_echo map go2_2/map` gives the spawn offset; if not, the spawn pose did not reach `slam.launch.py` |
| SLAM drifts, or the map flickers and jumps | Two publishers on `map` to `odom`. Confirm `publish_map_odom_tf:=false` reached the simulator |
| slam_toolbox never produces a map | Check `/scan` is publishing. If empty, the converter is not seeing `/velodyne_points/points` |
| `/scan` publishes but every range is `inf` | The height band in `pointcloud_to_laserscan.yaml` is wrong for your world |
| Advice online mentions `gzserver` or `libgazebo_ros_*.so` | That is Gazebo Classic. Look for Gazebo Harmonic or `gz sim` instead |

## A note on Gazebo transport

The discovery failure in the table is worth understanding, because everything
about it points the wrong way. Gazebo transport finds peers over UDP multicast.
Under `network_mode: host` it picks a host interface, and if your loopback has
no `MULTICAST` flag, which is common, no process can find the simulation server.

What you see is a Gazebo window that never responds, `create` retrying
"Requesting list of world names" until it times out, `/clock` never ticking, and
`ros2 control list_controllers` reporting no controller manager. It looks like
Gazebo failed to start. It did not: the server runs fine, and its own log shows
the simulation running. It is simply invisible, and `gz topic -l` returns
nothing at all, which is the quickest way to confirm it.

`GZ_IP=127.0.0.1` in `docker-compose.yml` pins discovery to loopback. That is
correct here because every node runs inside the one container. If you ever split
nodes across containers or machines, this needs revisiting.

## A note on ROS discovery

Every ROS process is one DDS participant, and a two-robot exploration launch
runs about 55 of them. With `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`,
rmw_fastrtps ignores any Fast DDS XML and, since loopback has no `MULTICAST`
flag, finds peers only by unicast to the ports of participants 0 to 31. From
the 33rd process on, two late processes never discover each other, although
both still see the first 32. The first robot's nodes fit under the cap and
work; the second robot's Nav2 nodes start, but its `lifecycle_manager_navigation`
never sees `controller_server/get_state`. Depending on timing, a spawner or
`create` lands past the cap instead. Each `ros2` CLI call and the CLI daemon is
itself a participant, which is why successive `ros2 node list` calls disagree.

`docker-compose.yml` therefore sets `ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT`
and points `FASTRTPS_DEFAULT_PROFILES_FILE` at `fastdds_localhost.xml`, which
keeps traffic on 127.0.0.1 but probes 128 participants. Both are container
settings, so recreate it: `docker compose up -d`. Stop any running
`ros2 daemon` inside so it restarts with the new settings.

Until 2 November 2026 that profile never applied. The variable was
`FASTDDS_DEFAULT_PROFILES_FILE`, which Jazzy's Fast DDS 2.14 does not read, and
2.14 rejects `maxInitialPeersRange` under `<rtps>`. Everything ran on Fast DDS's
defaults, shared memory included. After a host reboot, every new node then froze
in `SharedMemTransport::OpenInputChannel`. The profile now uses UDP only. A
process run with another profile, or none, cannot see the nodes that use it.

## A note on snap Docker and "permission denied"

If Docker came from the snap, `docker compose stop`, `restart` and `down` can
start failing with:

```
Error response from daemon: Cannot restart container <id>: permission denied
```

Confusingly, `docker compose up -d` still works. The daemon is not allowed to
signal the container's processes, because the snap's AppArmor profile no longer
matches the running kernel. A kernel upgrade without a reboot, or a reboot into
a different kernel, is the usual trigger.

```bash
sudo snap restart docker
```

That reloads the profile and fixes it outright. It stops every container on the
machine, including the website stack, so do it when nothing is mid-run. If it
does not take, reload the profile directly:

```bash
sudo apparmor_parser -r /var/lib/snapd/apparmor/profiles/snap.docker.dockerd
```

Until you can run either, kill the processes inside the container instead. That
is as good as a restart for our purposes, because `init: true` in
`docker-compose.yml` makes PID 1 an init that reaps orphans:

```bash
docker compose exec robot bash -lc '
ps -eo pid=,stat=,comm= | while read pid stat comm; do
  [ "$pid" = "1" ] && continue
  case "$stat" in Z*) continue;; esac
  case "$comm" in bash|sh|ps|awk|grep|sed|sleep|read|while) continue;; esac
  kill -9 "$pid" 2>/dev/null
done'
```

## Rendering and performance

Gazebo Harmonic renders with `ogre2`, and it needs real OpenGL. On a machine
with working GPU drivers it is fine. In software it is slow, and the Gazebo
window often comes up black or stops responding, which is a rendering failure
rather than the simulation being broken.

`docker-compose.gpu.yml` passes `/dev/dri` through, adds the
container user to the host's `render` and `video` groups, and turns software
rendering off. The setup snippet enables it automatically by putting
`COMPOSE_FILE` in your `.env`, so `docker compose up -d` already picks it up.
It is tested on AMD and Intel integrated graphics. NVIDIA needs the NVIDIA
Container Toolkit on the host and a `gpus: all` entry, which is not set up here.

Mounting `/dev/dri` without the group ids is the trap. It looks like it should
work, GL falls back to `llvmpipe` anyway, and nothing in any log says so. The
`glxinfo` check from "First time setup" in the [README](../README.md#first-time-setup) is the only way to tell.

Software rendering stays available as a fallback for machines with no usable
driver, for WSL, and for CI. Drop the `docker-compose.gpu.yml` entry from
`COMPOSE_FILE` in your `.env` and the base file forces `llvmpipe`. Pair it with
`gui:=false`, since the part that copes worst in software is the Gazebo window
itself, while the physics server and the sensors are fine headless.

Either way, expect a real time factor below 1.0. Judge whether something works
by looking at topic activity rather than by how smooth the animation is, and use
simulation time rather than the wall clock. The launch files turn the 4D Lidar
L1 off (`disable_lidar_l1:=true`), `exploration.launch.py` turns the RGB camera
off (`disable_camera:=true`), and the RealSense D455 runs at a reduced
`160x120` 10 Hz resolution for `cliff_guard` (disable it with
`disable_d455:=true` only when benchmarking without cliff protection). The
Velodyne stays on because SLAM, `rko_lio`, and Nav2 need it.

Navigation is the most sensitive to this. Nav2's timeouts assume something close
to real time, so a slow simulation can make the controller server report that it
failed to make progress when nothing is actually misconfigured.

If `ogre2` is still too slow, the older `ogre` engine copes better on machines
without a GPU:

```bash
export GZ_SIM_RENDER_ENGINE=ogre
ros2 launch go2_bringup sim.launch.py
```
