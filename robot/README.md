# Robot

ROS 2 Jazzy workspace for the Unitree Go2, running in Docker. Includes the CHAMP
gait controller, Gazebo Harmonic simulation, mapping with slam_toolbox, and
autonomous navigation with Nav2.

Everything runs through Docker Compose, so any editor works.

| | |
|---|---|
| ROS 2 | Jazzy Jalisco |
| Ubuntu | 24.04 Noble, inside the container |
| Simulator | Gazebo Harmonic, gz sim 8 |
| Language | C++17, `ament_cmake` packages |
| Build tool | colcon |

Gazebo Classic is gone. Any tutorial mentioning `gzserver`, `spawn_entity.py` or
`libgazebo_ros_*.so` is for the old simulator and does not apply here. Look for
Gazebo Harmonic or `gz sim` instead.

This file gets you from a fresh clone to a robot walking in Gazebo. Everything
past that lives in [`docs/`](docs/):

| Guide | Read it when |
|---|---|
| [web-bridge.md](docs/web-bridge.md) | the dashboard buttons, rosbridge, `state_manager`, `node_controller`, adding a mission algorithm |
| [nav2-settings.md](docs/nav2-settings.md) | why each Nav2 setting has its value, with the measurements |
| [semantic-map.md](docs/semantic-map.md) | semantic object categories, camera detection, and 2D map projection |
| [navigation.md](docs/navigation.md) | sending Nav2 goals, exploration, cliff guard, geofencing, health checks, the settings navigation depends on |
| [mapping.md](docs/mapping.md) | building and saving a map, lidar odometry, map merging, and how slam_toolbox works |
| [random-worlds.md](docs/random-worlds.md) | generating random test worlds (R.C.3) |
| [multi-robot.md](docs/multi-robot.md) | running several namespaced robots in one world |
| [development.md](docs/development.md) | creating packages, building, naming, linters, unit tests, architecture diagrams, vendored code |
| [troubleshooting.md](docs/troubleshooting.md) | something is wrong; also rendering and performance |

## What you need on your machine

- Docker with the Compose plugin
- Linux with X11, for the Gazebo and RViz windows
- A working GPU driver. Gazebo Harmonic renders with `ogre2` and needs real
  OpenGL. Software rendering works but is slow and often shows a black Gazebo
  window. See "Rendering and performance" in
  [troubleshooting.md](docs/troubleshooting.md#rendering-and-performance).
- An editor. Anything works. See "Editor setup" in
  [development.md](docs/development.md#editor-setup).

Nothing else. No ROS install on the host, no Gazebo on the host. Everything
lives in the container.

## First time setup

Generate your `.env`. This records your user id, and your GPU group ids if you
have a GPU, so the container writes files you own and can actually use your
graphics card:

```bash
cd robot
{ printf 'UID=%s\nGID=%s\n' "$(id -u)" "$(id -g)"
  if [ -e /dev/dri/renderD128 ]; then
    printf 'COMPOSE_FILE=docker-compose.yml:docker-compose.gpu.yml\n'
    printf 'RENDER_GID=%s\n' "$(getent group render | cut -d: -f3)"
    printf 'VIDEO_GID=%s\n'  "$(getent group video  | cut -d: -f3)"
  else
    printf 'COMPOSE_FILE=docker-compose.yml\n'
  fi; } > .env
if command -v nvidia-smi > /dev/null && nvidia-smi -L > /dev/null 2>&1 &&
   command -v nvidia-ctk > /dev/null; then
  sed '/^COMPOSE_FILE=/s|$|:website/docker-compose.nvidia.yml|' .env > ../.env
else
  cp .env ../.env
fi
```

The second `.env`, at the repository root, gives the whole system the same
settings, plus the website's language model on an NVIDIA GPU when there is one.
Docker Compose reads `.env` automatically, so this is a one-off, and it is why
none of the commands in this file need `-f` flags. Do not skip it. Rerun the
whole snippet after changing GPU, rather than editing one of the two files.
Three things depend on it:

- `UID` and `GID`. Bash does not set `GID` at all and makes `UID` readonly, so
  passing them on the command line does not work. Without them the container
  falls back to uid 1000, which is wrong for anyone whose account is not 1000
  and leaves root-owned files in `ws/build` and `ws/install`. If that already
  happened: `sudo chown -R $USER:$USER ws`.
- `COMPOSE_FILE`. Selects hardware rendering when you have a GPU, and, in the
  root `.env`, an NVIDIA GPU for the website's language model when you have one
  and the NVIDIA Container Toolkit (`nvidia-ctk`). The snippet detects both for
  you. Without them, the model runs on the CPU, at about a minute per plan; see
  [website/docker-compose.nvidia.yml](../website/docker-compose.nvidia.yml).
- `RENDER_GID` and `VIDEO_GID`. `/dev/dri/renderD128` is owned by `root:render`
  with mode 660, so mounting the device is not enough on its own; the container
  user has to be in that group. These ids differ between machines. Get them
  wrong and GL silently falls back to software rendering with nothing in the
  logs to tell you.

Check it worked once the container is up:

```bash
docker compose exec robot glxinfo -B | grep "OpenGL renderer"
```

If that says `llvmpipe` you are on software rendering. If it names your actual
graphics card, you are set.

Build the image and start the container:

```bash
docker compose up -d
```

The first build downloads several gigabytes and takes a while. After that the
container starts in seconds.

Build the workspace:

```bash
docker compose exec robot bash
colcon build --symlink-install
source install/setup.bash
```

That `source` is needed only this once, because the workspace did not exist when
the shell opened. Every shell you open from now on sources it for you.

Windows open from the container without `xhost`: it reads your session's X
cookie, named by `XAUTHORITY`.

## The whole system in one command

From the repository root, not `robot/`:

```bash
docker compose up
```

That starts the ground station on <http://localhost:8080>, its backend, and
this container, which builds the workspace and then launches the two-robot
exploration with rosbridge. Neither the website nor the robots need any network
setting. The first run builds the images and the workspace, and takes a while.

Launch arguments go through `LAUNCH_ARGS`. The website lists the robots named in
`ROBOT_IDS`, so change both together:

```bash
LAUNCH_ARGS="num_robots:=1" ROBOT_IDS=go2_1 docker compose up
LAUNCH_ARGS="gui:=false rviz:=false" docker compose up -d   # no Gazebo or RViz window
```

To run the whole system in the course's tunnels world (see [Running](#running)),
starting the robots in its flat north-west room:

```bash
docker compose down
LAUNCH_ARGS="world:=/home/ws/src/go2_sim_world/worlds/tunnels.sdf world_init_x:=-8.8 world_init_y:=14.4" docker compose up -d
```

If the website is already running, recreate only the robot container:

```bash
LAUNCH_ARGS="world:=/home/ws/src/go2_sim_world/worlds/tunnels.sdf world_init_x:=-8.8 world_init_y:=14.4" docker compose up -d --force-recreate robot
```

| Variable | Default | Meaning |
|---|---|---|
| `LAUNCH_ARGS` | *empty*: two robots, a new random world, the Gazebo window and RViz | Any `exploration.launch.py` argument, listed under [Running](#running) |
| `ROBOT_IDS` | `go2_1,go2_2` | Robots the website lists |

The website's images are rebuilt at each `up`, so its code and dependencies
always match the checkout. `docker compose logs -f robot` follows the launch.

It is the same `go2_robot` container as the one below, launching instead of
idling, so only one of the two runs at a time: `docker compose down` in one
directory before `docker compose up` in the other. While the system runs,
`docker compose exec robot bash` from the root opens a shell in it.

## Every day use

The container keeps running in the background. Every terminal you work in
starts with the same two lines, and nothing else:

```bash
cd robot
docker compose exec robot bash
```

ROS and your built workspace are both sourced automatically by that shell. You
do not need to run `source install/setup.bash`. The one exception is a shell you
opened *before* creating a brand new package: it will not know about the new
package until you re-source or, more simply, open a fresh shell.

### Why you need several terminals

ROS programs do not exit. `ros2 launch` runs until you press Ctrl-C, printing as
it goes, so it owns that terminal for as long as the simulation is up. Teleop is
the same: it sits there reading your keystrokes. Neither gives you a prompt
back, so anything else you want to do needs its own terminal. It is the same
reason you would not run a web server and `curl` in one window.

A normal session is three terminals, each opened with the two lines above:

| Terminal | Command | Lifetime |
|---|---|---|
| 1, the simulation | `ros2 launch go2_bringup sim.launch.py` | left running for hours |
| 2, driving | `ros2 run teleop_twist_keyboard teleop_twist_keyboard` | left running, needs keyboard focus |
| 3, looking | `ros2 topic echo`, `ros2 node info`, `rviz2` | free prompt, used constantly |

Terminal 2 only sends movement while its window has focus, because it reads raw
keystrokes. Click on it before pressing keys.

Once you are writing code, terminal 2 usually becomes your build-and-run window
instead: Ctrl-C your node, `colcon build --packages-select <pkg>`, run it again.
Terminal 1 stays up the whole time. You do not restart the simulator to test a
change, which saves a lot of waiting.

Quick checks that the environment is alive:

```bash
ros2 topic list      # ROS is sourced
rviz2                # RViz opens
gz sim --versions    # reports 8.x
```

If windows stop opening after you log out and back in, run `docker compose up -d`
on the host: it recreates the container with the new session's X cookie.

### Shutting down

From `robot/`:

```bash
docker compose down       # stops and removes the container
docker compose stop       # same, but keeps it for a faster restart
```

Either one kills every process inside the container, including the Gazebo
instances that ignore Ctrl-C, which is why this is the reliable way to stop.
Ctrl-C in your terminals first is optional. Use `docker compose restart robot`
instead when you want a clean slate but intend to keep working.

To restart only the simulation, keeping the container and your open terminals:

```bash
docker compose run --rm reset
```

It kills every launch and node in the robot container (SIGTERM, then SIGKILL
for anything that ignores it, Gazebo included). It works from `robot/` and from
the repo root:

- In the full system (`docker compose up -d` at the root), it relaunches the
  exploration on its own. Follow it with `docker compose logs -f robot`.
  It relaunches with the `LAUNCH_ARGS` the container was created with, so it
  cannot switch worlds. The dashboard's **Réinitialiser la simulation** can,
  between a new random world and `tunnels.sdf` (see
  [random-worlds.md](docs/random-worlds.md)). For any other world, recreate the robot container with
  new `LAUNCH_ARGS`, as in [The whole system in one command](#the-whole-system-in-one-command).
- In the dev container, your shells stay at a prompt; relaunch by hand in
  terminal 1.

Nothing is lost either way. Your source, and `build`, `install` and `log`, live
on the host and are only bind-mounted in.

If you do stop things by hand rather than shutting the container down, confirm
nothing survived before relaunching:

```bash
pgrep -c -f "gz sim"      # expect 0
```

### Ctrl-C does not always kill everything

Pressing Ctrl-C on `ros2 launch` asks its children to stop, and Gazebo regularly
ignores that. You will see it in the log as:

```
[ERROR] [gazebo-1]: process[gazebo-1] failed to terminate '5' seconds after
receiving 'SIGINT', escalating to 'SIGTERM'
```

Sometimes even that is not enough, and a Gazebo server, a
`robot_state_publisher` and the EKF nodes stay alive after your prompt comes
back. Launch again and now two simulations are running at once, fighting over
the same topic names.

The symptoms look contradictory rather than obviously fatal:

- `/clock` publishes normally, so the simulation looks alive
- `/joint_states`, `/imu/data` and `/odom` are all silent
- `ros2 control list_controllers` reports both controllers `active`
- the robot is visible in Gazebo but ignores everything

Your bridges and controllers attached to one Gazebo instance while the robot
lives in another. Nothing is broken, there are just two of everything.

Check for it whenever the simulation behaves impossibly:

```bash
pgrep -c -f "gz sim"        # expect 1 while running, 0 when stopped
pgrep -af "ros2 launch"     # expect one line, not several
```

The reliable fix is to clear every stray process at once, either without
restarting the container or by restarting it:

```bash
docker compose run --rm reset     # keeps the container and your shells
docker compose restart robot      # full restart
```

Your shells stay usable, but anything they were running is gone, so relaunch in
terminal 1. Do this before debugging any "impossible" behaviour, rather than
after.

## Running

In terminal 1, pick one of these. They are alternatives, not steps, and each one
already starts the simulator:

```bash
ros2 launch go2_bringup sim.launch.py          # simulation only
ros2 launch go2_bringup slam.launch.py         # simulation plus live mapping and Nav2
ros2 launch go2_bringup nav.launch.py map:=src/go2_nav/maps/arena.yaml
ros2 launch go2_bringup exploration.launch.py  # slam, ready for an exploration mission
```

Each of those is a world plus one robot. For more than one robot you start the
two halves yourself; see [multi-robot.md](docs/multi-robot.md).

All four take these:

| Argument | Default | Meaning |
|---|---|---|
| `rviz` | `false` on `sim`, `true` on the others | Open RViz |
| `gui` | `true` | Open the Gazebo window. Set false to run headless |
| `headless_rendering` | `false` | With `gui:=false` and no X display, render the lidar through EGL |
| `world` | random on `slam` and `exploration`, `arena.sdf` on `sim` and `nav` | Path to the Gazebo world |
| `clock_rate` | `250` | Times per simulated second `/clock` is published. Gazebo steps every 1 ms, but every node handles every `/clock` message: at 1000, two robots ran at 0.46 of real time with the Gazebo window open, against 0.87 at 250 |

Random worlds ([random-worlds.md](docs/random-worlds.md)):

| Argument | Default | Meaning |
|---|---|---|
| `seed` | new each launch | Rebuild a world; its seed is in `/home/ws/worlds_generated/generated.sdf` |
| `randomize` | `false` | On `sim`, generate a world instead of the arena |

`exploration.launch.py` also takes:

| Argument | Default | Meaning |
|---|---|---|
| `num_robots` | `2` | Robots, named `go2_1`, `go2_2`, ... |
| `robot_spacing` | `2.5` | Metres between spawns along x, from (0, 0) |
| `startup_stagger_sec` | `0.0` | Seconds between spawning consecutive robots |
| `nav_startup_delay_sec` | `15.0` | Seconds between spawning a robot and starting its SLAM/Nav2 stack |
| `nav_stagger_sec` | `15.0` | Seconds between the robots' SLAM/Nav2 stacks. Started together, they overload the machine and one Nav2 can stay inactive |
| `disable_camera` | `false` | Leave out the RGB camera, which the semantic map and patrols (R.F.29) use, to spare Gazebo |

`sim.launch.py` also takes:

| Argument | Default | Meaning |
|---|---|---|
| `namespace` | *empty* | Put the robot under `/go2_1` and so on. Empty reproduces the un-namespaced graph exactly |
| `web_bridge` | `true` | Start rosbridge and `node_controller` for the website. See [web-bridge.md](docs/web-bridge.md) |
| `rosbridge_port` | `9090` | Port rosbridge listens on |
| `disable_camera` | `false` | Leave out the mono/RGB camera |
| `disable_d455` | `false` | Leave out the RealSense depth camera, and with it the stop short of a drop |
| `disable_lidar_l1` | `true` | Leave out the 4D Lidar L1 |
| `disable_velodyne_lidar` | `false` | Leave out the Velodyne. SLAM needs it |
| `initial_battery_percent` | `100.0` | Battery percentage when each simulated robot starts |
| `lock_battery_percent` | `false` | Keep the battery fixed at `initial_battery_percent` |

At or below the threshold, a robot exploring or following a trajectory returns
home. So does an idle robot away from its base, such as one whose exploration
ended where it was, once: if the operator stops that walk, it stays put until
the battery is above the threshold again.

To test the low-battery return-home threshold without waiting for the battery
model to drain, start the simulation at or below the default 30% threshold:

```bash
ros2 launch go2_bringup sim.launch.py initial_battery_percent:=30.0
```

To keep the value fixed for the entire run, add
`lock_battery_percent:=true`.

The same argument is available on `slam.launch.py`, `nav.launch.py`,
`exploration.launch.py`, and `multi_robot.launch.py`. Values outside 0--100 are
clamped by the state manager.

`ros2 launch go2_bringup <file> --show-args` lists the rest.

Use `gui:=false` to run without a display, for CI or over plain SSH. With no X
display at all, also pass `headless_rendering:=true`, or the Velodyne publishes
nothing. The Gazebo window runs in its own process: if it crashes, as it can
when a model is removed, it reopens within seconds and the simulation runs on.

`arena.sdf` (in `go2_sim_world/worlds/`) is a bounded 12 m by 10 m room with
three interior walls and four free-standing obstacles. The vendored
`default.sdf` is an open 100 by 100 m ground plane with five obstacles and no
walls; SLAM has nothing to match scans against there, AMCL cannot localise in
the resulting map, and frontier exploration would never terminate because the
boundary between free and unknown space never closes. It is still reachable:

```bash
ros2 launch go2_bringup sim.launch.py \
  world:=$(ros2 pkg prefix --share unitree_go2_description)/worlds/default.sdf
```

`tunnels.sdf` is the course's world
([source](https://github.com/lajoiepy/inf3995-simulation)): corridors, hills
and a ramp up to a gallery. Start the robots in its flat north-west room:

```bash
ros2 launch go2_bringup exploration.launch.py \
  world:=$(ros2 pkg prefix --share go2_sim_world)/worlds/tunnels.sdf \
  world_init_x:=-8.8 world_init_y:=14.4
```

### Driving the robot

In terminal 2. The package and the executable have the same name, so it appears
twice, and leaving one out is the most common mistake here:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

It prints its key layout on start. The `u i o / j k l / m , .` block moves the
robot, `k` stops, `q` and `z` change speed. It only sends commands while that
terminal has focus.

Teleop starts at 0.5 m/s, above the 0.3 m/s the gait allows, so CHAMP clamps it
to the ceiling. Press `z` two or three times before driving; the robot is much
more stable slow. The default world has boxes and cylinders in it, and hitting
one at speed topples the robot.

Falling over is normal for a legged robot, not a sign of a broken setup. There
is no get-up behaviour, so restart terminal 1 to respawn it. Do not use Gazebo's
world reset service instead: a reset restores the world to its original state,
and since the robot is added afterwards by `ros_gz_sim create`, resetting
deletes it.

If nothing moves, work down the chain from terminal 3:

```bash
ros2 topic echo /cmd_vel              # while pressing keys, is teleop sending?
ros2 control list_controllers         # are both controllers active?
ros2 topic echo /odom/ground_truth --once   # has it fallen? z ~0.24 up, 0.10 down
```

A `z` near 0.10 means the robot is lying on the ground, where it still twitches
its legs and drifts slowly, which reads as nothing moving.

## Test tools

Simulation only, in `go2_sim_tools`. Run them in a second terminal while a
launch is up; `--help` lists the flags. A "list" flag takes several values. To send `go_to`
to one robot of several, add `--ros-args -r __ns:=/go2_1`; the goal is then in
that robot's map frame, which starts at its spawn.

Their files go to `robot/ws/trials/` (`/home/ws/trials` in the container),
which git ignores: `csv/`, `maps/` and `images/`. A relative name lands in
the matching folder, an absolute path is used as given.

### Adding obstacles during a mission

Every simulation launch starts `obstacle_bridge`, which adds obstacles to the
running world (R.F.18), from a terminal or, through rosbridge, the station:

```bash
S="ros2 service call /spawn_obstacle go2_msgs/srv/SpawnObstacle"
$S "{}"                                    # box 1.75 m ahead of the only robot
$S "{robot_id: go2_2, shape: cylinder, color: blue}"   # in front of go2_2
$S "{at_position: true, x: 2.0, y: 1.0}"   # at a world point
R="ros2 service call /remove_obstacle go2_msgs/srv/RemoveObstacle"
$R "{name: obstacle_1}"                    # one obstacle
$R "{}"                                    # every obstacle the bridge added
```

| `SpawnObstacle` field | Default | Meaning |
|---|---|---|
| `robot_id` | the only robot | drop in front of this robot |
| `at_position`, `x`, `y` | `false` | drop at this world point instead |
| `shape` | `box` | `box` or `cylinder` |
| `color` | `orange` | `red`, `green`, `blue`, `yellow`, `orange`, `purple`, `white`, `black`, `grey`, or `'#rrggbb'`, quoted |
| `size` | `0.5` | side or diameter |
| `height` | `1.0` | below 0.30 m the scan misses it |
| `lead` | `1.5` | metres to the obstacle's near face, 0.9 minimum |
| `offset` | `0.0` | sideways shift, positive to the left |
| `force` | `false` | skip the placement rules below, but never land on a robot |

The reply gives `success`, a `message` with the reason when refused, the
`name`, and the `x`, `y` where it went.

From the Gazebo window, drag `obstacle_box` or `obstacle_cylinder` from the
Resource Spawner panel, on the right, into the scene. The panel opens on Gazebo
Fuel's online models, which the bridge does not follow: click the
`go2_sim_world/models` path, first under Local resources, to list ours. Both are the default
`/spawn_obstacle` obstacle, static and orange. Move one with the translate tool
(T) or turn it with the rotate tool (R); delete it with right-click, Remove, or
`$R "{name: obstacle_box}"`. Gazebo names repeats `obstacle_box_0`, `_1` and so
on. The bridge follows them in Gazebo's poses within half a second: its
placement rules keep off them, and `$R "{}"` removes them too. The Shapes
toolbar's box, sphere and cylinder are not followed, and a robot can push them.

### `map_world` vs frontier exploration

| | `map_world` | Frontier exploration |
|---|---|---|
| Purpose | test tool | the mission (R.F.4) |
| Knows the world | yes, reads the `.sdf` | no, follows frontiers on the merged `/map` |
| Robots | one, simulation only | one or more, simulation or real |
| Output | a saved reference map | a live SLAM map per robot (`/go2_N/map`), merged onto `/map` by `map_merger` |

`compare_maps` scores an exploration against the `map_world` reference. With
one robot, the same seed gives the same world:

```bash
# 1. Reference map of a new random world
ros2 launch go2_bringup slam.launch.py rviz:=false
grep -m1 seed /home/ws/worlds_generated/generated.sdf     # say 206788418
ros2 run go2_sim_tools map_world --world /home/ws/worlds_generated/generated.sdf --output reference
# 2. Stop it, then explore the same world: one robot, same seed
ros2 launch go2_bringup exploration.launch.py num_robots:=1 seed:=206788418
ros2 service call /go2_1/exploration/start go2_msgs/srv/StartExploration "{robot_id: go2_1}"
ros2 topic echo /go2_1/exploration_status --field status  # 1 running, 2 done, 3 failed
# 3. Compare, during or after
ros2 run go2_sim_tools compare_maps --reference reference.yaml --robots go2_1 --image explored.ppm
```

With two robots, the second spawn changes the layout, so generate one file and
give it to both launches:

```bash
W=/home/ws/trials/worlds/world.sdf
ros2 run go2_sim_world generate_world.py --spawn 0,0 --spawn 2.5,0 --output $W
# slam.launch.py world:=$W and map_world as above, then exploration.launch.py world:=$W
ros2 run go2_sim_tools compare_maps --reference reference.yaml --robots go2_1 go2_2
```

It prints the share of the reference's floor explored, of its walls found, and
of the mapped walls it confirms (phantoms lower that one), for all robots and
each alone. In the image, orange is missed floor, red missed walls, blue walls
only the exploration has. Saved maps work too: `--map go2_1.yaml go2_2.yaml
--offset 0,0 2.5,0`.

### Flags

**`generate_world.py`** (`ros2 run go2_sim_world generate_world.py`): write a
random world.

| Flag | Default | Meaning |
|---|---|---|
| `--seed` | new | rebuild a previous world |
| `--spawn X,Y` | `0,0` | point to keep clear; repeat once per robot |
| `--output` | `/home/ws/worlds_generated/generated.sdf` | file to write |
| `--interior-walls` | 3 to 5 | fix the wall count |
| `--obstacles` | 2 to 4 | fix the obstacle count |

**`go_to`**: send one Nav2 goal.

| Flag | Default | Meaning |
|---|---|---|
| `--x`, `--y` | | goal, map frame |
| `--world` | | running `.sdf`; refuses unreachable goals. Omit on the real robot |
| `--suggest` | | print reachable points and exit |
| `--from X,Y` | `0,0` | where `--suggest` starts from |
| `--timeout` | `120` | seconds before cancelling |

**`map_world`**: tour a world and save its map.

| Flag | Default | Meaning |
|---|---|---|
| `--world` | | running `.sdf`, required |
| `--output` | `<world>_<time>` | map path, no extension |
| `--goal-timeout` | `120` | seconds per waypoint |

**`compare_maps`**: score maps against a reference.

| Flag | Default | Meaning |
|---|---|---|
| `--reference` | | reference `.yaml`, required |
| `--robots` | | list of robots whose live maps to read; none reads `/map` |
| `--map` | | list of saved `.yaml` maps, instead of live ones |
| `--offset X,Y` | `0,0` | list: spawn of each `--map`, or one for all |
| `--tolerance` | `0.10` | metres a wall may be off and still match |
| `--wait` | `10` | seconds to wait for live maps |
| `--csv` | `compare_maps_<time>.csv` | results file |
| `--image` | | also write a `.ppm` of the differences |

**`obstacle_trial`**: drive one robot, drop an obstacle in its path, score the
dodge. Runs every combination of the lists, unless `--random`.

| Flag | Default | Meaning |
|---|---|---|
| `--start X,Y` | `0,0` | list of starts; each start and goal pair is a route |
| `--goal X,Y` | `5,0` | list of goals |
| `--random-goal` | | random goal per trial, 3 m or more from its start |
| `--random-route` | | random start and goal per trial |
| `--lead` | `1.5` | list: metres to the obstacle when it appears, 0.9 minimum |
| `--offset` | `0.0` | list: sideways shift, positive to the left |
| `--trigger` | `1.0` | list: metres walked before it appears |
| `--at X,Y` | | list: drop at these points instead |
| `--shape` | `box` | list: `box`, `cylinder` |
| `--size` | `0.5` | list: side or diameter |
| `--height` | `1.0` | below 0.30 m the scan misses it |
| `--repeat` | `1` | runs per combination; with `--random`, trial count |
| `--random` | | draw numbers in each list's range, pick the rest |
| `--seed` | | replay a random run |
| `--world` | | running `.sdf`; checks routes and drop spots |
| `--world-name` | `arena` | Gazebo world name, when `--world` is omitted |
| `--timeout` | `180` | seconds per leg |
| `--csv` | `obstacle_trial_<time>.csv` | results file |
| `--trajectory-csv` | | also save every pose |

**`obstacle_drop`**: drop obstacles in front of robots driven by something
else, the explorer for instance.

| Flag | Default | Meaning |
|---|---|---|
| `--world` | | running `.sdf`, required |
| `--robots` | | list of namespaces; none for one robot |
| `--every` | `40` | seconds between drops |
| `--count` | `4` | drops in all |
| `--start-after` | `20` | seconds before the first |
| `--lead`, `--offset`, `--size` | `1.5`, `0.0`, `0.5` | as above; a range is drawn from per drop |
| `--shape` | `box` | list; one picked per drop |
| `--height` | `1.0` | obstacle height |
| `--seed` | | repeat the draws |
| `--watch` | `20` | seconds to follow the robot after a drop |
| `--duration` | `600` | stop dropping after this |
| `--remove` | | remove each obstacle after its watch |
| `--csv` | `obstacle_drop_<time>.csv` | results file |

The bridge and both tools drop only where the world generator could place
an obstacle: against a wall at most, 1.2 m from other obstacles, 0.9 m from
robots, never sealing a passage. Results:
[navigation.md](docs/navigation.md#obstacles-that-appear-during-a-mission).
`robot_scan_filter`, in `go2_nav`, is not run by hand; `slam.launch.py` starts
it.

## How the pieces fit together

Three couplings to know about before debugging anything. Two of them have
already caused real failures.

The transform tree is `map` to `odom` to `base_footprint` to `base_link`. Once a
namespace is in play under SLAM, each robot gets its own map frame:
`map` to `go2_1/map` to `go2_1/odom` and so on, while `map_merger` combines
their `/go2_N/map` grids onto the shared `/map`. `odom` to
`base_footprint` comes from two `robot_localization` EKF nodes started by
`robot.launch.py`, fused with `rko_lio` lidar-inertial odometry when the
Velodyne is enabled. `map` to `odom` is owned by slam_toolbox while mapping and
by AMCL while navigating, so the simulator's own static publisher for that edge
has to be switched off. `slam.launch.py` and `nav.launch.py` do that by passing
`publish_map_odom_tf:=false`. If you write a launch file that starts the
simulator and a localiser yourself, do the same, or the tree will flicker
between two publishers and SLAM will look like it is drifting.

The Velodyne is a 3D lidar publishing `PointCloud2` on
`/velodyne_points/points`, but slam_toolbox and the Nav2 costmaps consume
`LaserScan` (plus a ground-filtered 3D cloud). `go2_nav/launch/scan_converter.launch.py`
runs `ground_filter` first to strip sloped ground on hills, then flattens the
obstacle cloud into `/scan` via `pointcloud_to_laserscan` (and splits out peer
robots via `robot_scan_filter` in multi-robot runs). Its height band in
`config/pointcloud_to_laserscan.yaml` is the setting most likely to need tuning:
too low and the ground reads as a wall of obstacles, too high and low obstacles
are missed.

Velocity commands reach the robot as
`controller_server` to `/cmd_vel_nav` to `velocity_smoother` to
`/cmd_vel_smoothed` to `collision_monitor` to `/cmd_vel` to `cliff_guard` to
`/cmd_vel_safe`, which CHAMP subscribes to. Every link in that chain has to be
configured or the robot sits still while Nav2 reports a perfectly good plan.
Under a namespace every one of those is prefixed, `/go2_1/cmd_vel` and so on,
and the remap that feeds CHAMP is relative for exactly that reason.

`cliff_guard` stops any command that heads for a drop; see
[navigation.md](docs/navigation.md#stopping-short-of-a-drop).

A mission algorithm that navigates sends goals to Nav2 rather than velocities
to `/cmd_vel`, so Nav2 stays the only thing driving the robot. The frontier
explorer works that way, and `state_manager` stops the active behavior and
publishes zero velocity on stop or return-to-home.
