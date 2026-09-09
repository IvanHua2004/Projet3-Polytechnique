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

## What you need on your machine

- Docker with the Compose plugin
- Linux with X11, for the Gazebo and RViz windows
- A working GPU driver. Gazebo Harmonic renders with `ogre2` and needs real
  OpenGL. Software rendering works but is slow and often shows a black Gazebo
  window. See Rendering and performance.
- An editor. Anything works. See the editor note under Development.

Nothing else. No ROS install on the host, no Gazebo on the host. Everything
lives in the container.

## First time setup

Run this once per host reboot so the container can open windows on your display:

```bash
xhost +local:
```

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
```

Docker Compose reads `.env` automatically, so this is a one-off, and it is why
none of the commands in this file need `-f` flags. Do not skip it. Three things
depend on it:

- `UID` and `GID`. Bash does not set `GID` at all and makes `UID` readonly, so
  passing them on the command line does not work. Without them the container
  falls back to uid 1000, which is wrong for anyone whose account is not 1000
  and leaves root-owned files in `ws/build` and `ws/install`. If that already
  happened: `sudo chown -R $USER:$USER ws`.
- `COMPOSE_FILE`. Selects hardware rendering when you have a GPU. The snippet
  detects this for you.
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

If a window hangs on "not responding", re-run `xhost +local:` on the host, not
in the container.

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

The reliable fix is to restart the container, which clears every stray process
at once:

```bash
docker compose restart robot
```

Your shells stay usable, but anything they were running is gone, so relaunch in
terminal 1. Do this before debugging any "impossible" behaviour, rather than
after.

## Running

In terminal 1, pick one of these. They are alternatives, not steps, and each one
already starts the simulator:

```bash
ros2 launch go2_bringup sim.launch.py     # simulation only
ros2 launch go2_bringup slam.launch.py    # simulation plus live mapping
ros2 launch go2_bringup nav.launch.py map:=src/go2_nav/maps/my_map.yaml
```

These arguments work on all three:

| Argument | Default | Meaning |
|---|---|---|
| `rviz` | `false` on `sim`, `true` on `slam` and `nav` | Open RViz |
| `gui` | `true` | Open the Gazebo window. Set false to run headless |
| `world` | `default.sdf` | Path to the Gazebo world |
| `disable_d455` | `true` | Leave out the RealSense depth camera |
| `disable_lidar_l1` | `true` | Leave out the 4D Lidar L1 |
| `disable_velodyne_lidar` | `false` | Leave out the Velodyne. SLAM needs it |

Use `gui:=false` to run without a display, for CI or over plain SSH. Do not
unset `DISPLAY` instead: with no display reachable, the Gazebo window aborts and
takes the physics server down with it.

### Driving the robot

In terminal 2. The package and the executable have the same name, so it appears
twice, and leaving one out is the most common mistake here:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

It prints its key layout on start. The `u i o / j k l / m , .` block moves the
robot, `k` stops, `q` and `z` change speed. It only sends commands while that
terminal has focus.

Teleop starts at 0.5 m/s, which is the fastest this gait handles. Press `z` two
or three times before driving; the robot is much more stable slow. The default
world has boxes and cylinders in it, and hitting one at speed topples the robot.

Falling over is normal for a legged robot, not a sign of a broken setup. There
is no get-up behaviour, so restart terminal 1 to respawn it. Do not use Gazebo's
world reset service instead: a reset restores the world to its original state,
and since the robot is added afterwards by `ros_gz_sim create`, resetting
deletes it.

If nothing moves, work down the chain from terminal 3:

```bash
ros2 topic echo /cmd_vel              # while pressing keys, is teleop sending?
ros2 control list_controllers         # are both controllers active?
ros2 topic echo /odom/ground_truth --once   # has it fallen? z 0.30 up, 0.10 down
```

A `z` near 0.10 means the robot is lying on the ground, where it still twitches
its legs and drifts slowly, which reads as nothing moving.

## Development

### Folder structure

```
robot/
├── Dockerfile
├── docker-compose.yml
├── docker-compose.gpu.yml
├── entrypoint.sh
├── ros_setup.sh
└── ws/                          the colcon workspace
    ├── src/                     the only place you hand-edit
    │   ├── unitree_go2_ros2/    vendored upstream, do not modify
    │   ├── go2_bringup/         top level launch files
    │   ├── go2_nav/             Nav2 and slam_toolbox configuration
    │   ├── go2_autonomy/        exploration and obstacle avoidance, not written yet
    │   └── go2_sim_world/       random world generation, not written yet
    ├── build/                   generated by colcon
    ├── install/                 generated by colcon
    └── log/                     generated by colcon
```

Only ever hand-edit files under `src/`. The other three are regenerated by
`colcon build`, are gitignored, and should never be committed. Deleting them is
always safe; see Build commands.

### Where new code goes

One package per concern, and they only talk to each other through ROS topics,
services and actions, never by including each other's headers.

| Package | Owns | Status |
|---|---|---|
| `unitree_go2_ros2` | robot description, CHAMP gait controller, Gazebo bringup | vendored, read only |
| `go2_bringup` | top level launch files, the single entry point | exists |
| `go2_nav` | Nav2 parameters, slam_toolbox parameters, maps | exists |
| `go2_autonomy` | exploration, frontier selection, obstacle avoidance | to write |
| `go2_sim_world` | random world generation | to write |

`go2_bringup` is the single command that ties everything together, which is
what satisfies R.C.2. When you add a package, it gets composed in there rather
than being launched separately.

Do not edit `unitree_go2_ros2`. If you need different behaviour from it,
override the parameter or the launch argument from `go2_bringup`. The three
patches we do carry are listed under Vendored code, and each one is a cost the
next time we update it.

### Creating a package

```bash
cd /home/ws/src
ros2 pkg create --build-type ament_cmake go2_autonomy \
  --dependencies rclcpp geometry_msgs sensor_msgs nav_msgs
```

Then build it and check it appears:

```bash
cd /home/ws
colcon build --packages-select go2_autonomy
source install/setup.bash     # only because the package is new to this shell
ros2 pkg list | grep go2
```

Always `ament_cmake`, never `ament_python`. We are a C++ project. Launch files
are still Python, which is normal and does not make the package a Python one.

### Package layout

```
go2_autonomy/
├── package.xml            dependencies, one <depend> per package you include
├── CMakeLists.txt         targets and install rules
├── include/
│   └── go2_autonomy/      headers, .hpp, namespaced by package
├── src/                   implementation, .cpp
├── launch/                .launch.py
├── config/                .yaml parameter files
└── test/                  unit tests
```

The `include/go2_autonomy/` nesting is not optional. It means other packages
include your header as `#include "go2_autonomy/explorer.hpp"`, which is what
makes the include unambiguous once several packages are on the path.

Anything a launch file or another package needs at runtime has to be installed
by `CMakeLists.txt`. A common first mistake is adding a `config/` or `launch/`
directory and forgetting the install rule, then wondering why the launch file
is not found:

```cmake
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)
```

Every package you `#include` from must appear in `package.xml` as `<depend>`
and in `CMakeLists.txt` as `find_package`. If it builds on your machine but not
on a clean checkout, this is almost always why.

### Build commands

```bash
cd /home/ws

colcon build --symlink-install                    # everything, first time
colcon build --packages-select go2_autonomy       # just one package
colcon build --packages-up-to go2_bringup         # a package and its dependencies
```

Rebuilding a package you already have needs no `source`: the shell is already
pointing at `install/`, and the new binary lands in the same place. You only
re-source, or open a new shell, after creating a package that did not exist when
the shell started.

`--symlink-install` symlinks launch files, YAML and other installed data
instead of copying, so editing a launch file or a config takes effect without
rebuilding. C++ changes still need a rebuild, always.

Use `--packages-select` while iterating. A full rebuild of the vendored CHAMP
code takes far longer than your own package does.

If a build fails in a way that makes no sense, delete the artifacts and start
again. Stale CMake caches cause more confusing errors than real bugs do:

```bash
rm -rf build install log && colcon build --symlink-install
```

### Editor setup

Generate a compile database so your editor gets real autocompletion and
error checking:

```bash
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
```

That writes `build/<package>/compile_commands.json`. Point clangd, the VS Code
C/C++ extension, or CLion at it. It is gitignored, so everyone generates their
own.

The paths inside it are container paths such as `/home/ws/src/...`,
while your editor sees host paths such as `robot/ws/src/...`. If you want the
editor to resolve ROS headers correctly, run it against the container. In VS
Code that is the Dev Containers extension, command palette, "Attach to Running
Container", and pick `go2_robot`. This is optional and nothing depends on it.

### Naming conventions

We follow the ROS 2 style guide, not Google's. The two are close, since ROS 2
started from Google's and changed some things, but where they differ we follow
ROS 2. That is deliberate: `ament_uncrustify` enforces ROS 2 formatting and it
fails the build, so picking ROS 2 style means the written rule and the tool
agree instead of fighting.

| Thing | Style | Example |
|---|---|---|
| Files | `snake_case`, `.hpp` and `.cpp` | `frontier_explorer.cpp` |
| Types, classes, structs, enums | `CamelCase` | `FrontierExplorer` |
| Methods and functions | `snake_case` | `compute_next_goal()` |
| Variables | `snake_case` | `current_pose` |
| Member variables | `snake_case_` | `robot_state_` |
| Constants and macros | `CAPITALS_WITH_UNDERSCORES` | `MAX_LINEAR_VELOCITY` |
| Namespaces | `snake_case` | `namespace go2_autonomy` |

Method naming is the main place the two differ: `compute_next_goal()`, not
`ComputeNextGoal()`. Types stay `CamelCase` in both. This also means ROS 2's own
source and the vendored CHAMP code follow the same convention we do, so you can
copy patterns from them directly.

Formatting rules the linter enforces, from the config shipped in our image:

- 2 spaces per indent level, never tabs
- 100 columns, not Google's 80
- the opening brace of a function, class or enum goes on its own line

ROS 2 names are always `snake_case`. That covers package names, node names,
topics, services, actions, parameters and message fields:

```
go2_autonomy            package
frontier_explorer       node
/exploration/goal       topic
max_linear_velocity     parameter
```

Header guards use `#pragma once`. Include your own package's headers with
quotes and everything else with angle brackets.

### Linting

`ros2 pkg create` adds `ament_lint_auto` and `ament_lint_common` as test
dependencies and writes this block into your `CMakeLists.txt`:

```cmake
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()
```

Those two `set` lines do the opposite of what they look like.
`set(<linter>_FOUND TRUE)` tells ament the linter is already satisfied, which
skips it. So a new package runs uncrustify, cppcheck, lint_cmake and xmllint,
but not cpplint and not the copyright check.

Delete the `ament_cmake_cpplint_FOUND` line in every package you create. Its own
comment says cpplint only works in a git repo, and we are one, so the reason for
skipping does not apply to us. cpplint is what checks include order and header
guards.

Doing that commits you to copyright headers, whether or not you also enable the
copyright linter, because cpplint has its own `legal/copyright` rule. Every
`.hpp` and `.cpp` needs a first line like:

```cpp
// Copyright 2026 INF3995-102
```

Without it you get three `No copyright message found` failures per file and a
red build, which is confusing when you never turned the copyright linter on.
Leave the `ament_cmake_copyright_FOUND` line alone; cpplint already covers it.

You do not have to fix formatting by hand. This rewrites the files in place:

```bash
ament_uncrustify --reformat src/go2_autonomy
```

Run the linters on their own for fast feedback, rather than a full `colcon test`
cycle:

```bash
ament_uncrustify src/go2_autonomy
ament_cpplint src/go2_autonomy
```

None of these check naming. Uncrustify does whitespace, braces and line width;
cpplint does includes and header guards. Neither will flag a `CamelCase()`
method. Naming is enforced at code review.

### Unit tests

gtest is not wired in by `ros2 pkg create`. A package that wants tests adds
`<test_depend>ament_cmake_gtest</test_depend>` to `package.xml` and this to the
`BUILD_TESTING` block:

```cmake
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_frontier_explorer test/test_frontier_explorer.cpp)
  target_link_libraries(test_frontier_explorer frontier_explorer)
```

The library target has to exist and be linked, otherwise the test cannot see
your class. That is what `target_link_libraries` above is for.

Then:

```bash
colcon test --packages-select go2_autonomy
colcon test-result --verbose
```

`colcon test` only prints a pass or fail summary, which is why the second
command is always worth running: it shows what actually failed. It also runs the
linters alongside your gtest, so a package with passing tests still fails if the
formatting is off. Check which one failed before assuming your code is broken.

Write tests for anything with real logic, such as frontier selection or a
costmap query. Do not try to unit test node wiring: test the plain C++ classes
underneath and keep the node a thin wrapper around them. That is also why the
layout above separates `include/` from `src/`.

## Making a map

### Why

SLAM builds an occupancy grid: a top-down picture of the environment where every
cell is free, occupied or unknown. Nav2's global planner needs one. Without a
map the robot can only react to what its lidar sees right now, and cannot plan a
route across a space larger than its own sensor range.

That splits the stack into two modes, and the difference is whether the robot
already knows the space:

| | `slam.launch.py` | `nav.launch.py` |
|---|---|---|
| Map | built live while you drive | loaded from a file |
| Does the robot know the space? | no, it is discovering it | yes, it localises inside it |
| Who publishes `map` to `odom` | slam_toolbox | AMCL |

Saving produces two files. The `.pgm` is the grid as a greyscale image, white
free, black occupied, grey unknown, and you can open it in any image viewer. The
`.yaml` holds the metadata that makes those pixels mean something: resolution in
metres per pixel, the origin, the free and occupied thresholds, and the path to
the `.pgm`. Commit both, so nobody has to redo the mapping run to use
navigation.

Worth being clear about why a human drives the robot here, when R.F.4 asks for
autonomous exploration. This is the development path, not the deliverable. You
need a map to test navigation against before the exploration node exists,
otherwise return-to-base and obstacle avoidance have nothing to run on. Later it
becomes the reference: map a world by hand, then check whether an autonomous run
produces something comparable.

### How

Start the mapping stack, drive around with teleop until the map in RViz looks
complete, then save it from another shell:

```bash
ros2 launch go2_bringup slam.launch.py
```

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

```bash
ros2 run nav2_map_server map_saver_cli -f src/go2_nav/maps/my_map
```

That writes `my_map.pgm` and `my_map.yaml`. Commit both. You can then navigate
on it:

```bash
ros2 launch go2_bringup nav.launch.py map:=src/go2_nav/maps/my_map.yaml
```

Set the initial pose in RViz with the "2D Pose Estimate" tool before giving a
goal. AMCL does not know where the robot is until you do.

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
`glxinfo` check from First time setup is the only way to tell.

Software rendering stays available as a fallback for machines with no usable
driver, for WSL, and for CI. Drop the `docker-compose.gpu.yml` entry from
`COMPOSE_FILE` in your `.env` and the base file forces `llvmpipe`. Pair it with
`gui:=false`, since the part that copes worst in software is the Gazebo window
itself, while the physics server and the sensors are fine headless.

Either way, expect a real time factor below 1.0. Judge whether something works
by looking at topic activity rather than by how smooth the animation is, and use
simulation time rather than the wall clock. The launch files start with the
RealSense D455 and the 4D Lidar L1 turned off for the same reason. The Velodyne
stays on because SLAM and Nav2 need it.

Navigation is the most sensitive to this. Nav2's timeouts assume something close
to real time, so a slow simulation can make the controller server report that it
failed to make progress when nothing is actually misconfigured.

## How the pieces fit together

Three couplings to know about before debugging anything. Two of them have
already caused real failures.

The transform tree is `map` to `odom` to `base_footprint` to `base_link`.
`odom` to `base_footprint` comes from two `robot_localization` EKF nodes in the
vendored launch file. `map` to `odom` is owned by slam_toolbox while mapping and
by AMCL while navigating, so the simulator's own static publisher for that edge
has to be switched off. `slam.launch.py` and `nav.launch.py` do that by passing
`publish_map_odom_tf:=false`. If you write a launch file that starts the
simulator and a localiser yourself, do the same, or the tree will flicker
between two publishers and SLAM will look like it is drifting.

The Velodyne is a 3D lidar publishing `PointCloud2` on `/velodyne_points/points`,
but slam_toolbox and the Nav2 costmaps consume `LaserScan`.
`go2_nav/launch/scan_converter.launch.py` flattens one into the other on
`/scan`. Its height band in `config/pointcloud_to_laserscan.yaml` is the setting
most likely to need tuning: too low and the ground reads as a wall of obstacles,
too high and low obstacles are missed.

Velocity commands reach the robot as
`controller_server` to `/cmd_vel_nav` to `velocity_smoother` to
`/cmd_vel_smoothed` to `collision_monitor` to `/cmd_vel`, which CHAMP
subscribes to. Every link in that chain has to be configured or the robot sits
still while Nav2 reports a perfectly good plan.

## Vendored code

`src/unitree_go2_ros2/` is a copy of
https://github.com/khaledgabr77/unitree_go2_ros2 at commit
`55ff151632a0220bf3ae0c0772392615d86da7a8`. It provides the Go2 description, the
CHAMP controller and the Gazebo bringup. Treat it as read only.

We carry three local changes against it, each marked with an `INF3995-102 patch`
comment:

1. `unitree_go2_sim/package.xml` declared a dependency on `unitree_applications`,
   which is not a real package. Corrected to `unitree_application`. Without this
   `rosdep install` fails.
2. The static `map` to `odom` transform publisher in
   `unitree_go2_sim/launch/unitree_go2_launch.py` is now behind a
   `publish_map_odom_tf` argument, defaulting to true, so mapping and
   navigation can turn it off.
3. The same file declared a `gui` argument but never used it, so Gazebo always
   started its window and there was no way to run headless. The argument is now
   wired up, and `gui:=false` runs the physics server on its own.

If you update the vendored copy, reapply all three and update the commit above.

## Troubleshooting

| Problem | Fix |
|---|---|
| RViz or Gazebo cannot connect to the display | Run `xhost +local:` on the host, not in the container |
| Files in `ws/build` are owned by root | Create `robot/.env` as shown in setup, rebuild, then `sudo chown -R $USER:$USER ws` |
| `ros2: command not found` in a container shell | You are in a shell that skipped the setup scripts. Use `docker compose exec robot bash` |
| `/clock` publishes but `/joint_states`, `/imu/data` and `/odom` are silent | Two simulations running at once. `pgrep -c -f "gz sim"` should be 1. Run `docker compose restart robot` and relaunch. See "Ctrl-C does not always kill everything" |
| Robot ignores teleop, everything else looks correct | Same as above, or the robot has fallen over. Check body height: `ros2 topic echo /odom/ground_truth --once`. Roughly 0.30 is standing, 0.10 is on its side |
| Gazebo not responding, `create` repeats "Requesting list of world names" then times out | Gazebo transport discovery. Check `GZ_IP=127.0.0.1` is set: `docker compose exec robot env \| grep GZ_IP`. See the note below this table |
| Gazebo window is black | Software rendering. Check `docker compose exec robot glxinfo -B \| grep "OpenGL renderer"`. If it says `llvmpipe`, see Rendering and performance |
| `glxinfo` says `llvmpipe` even with the GPU override on | `RENDER_GID` in `.env` is wrong for this machine. Re-run the setup snippet, then `docker compose up -d --force-recreate` |
| Gazebo exits at once with a render engine error | Check `LIBGL_ALWAYS_SOFTWARE` is really set: `docker compose exec robot env \| grep -i gl` |
| Gazebo aborts with a Qt error and takes the sim down | No display reachable. Use `gui:=false` rather than unsetting `DISPLAY` |
| `MESA-LOADER` or `libEGL` warnings on stderr | Normal under software rendering, not the cause of a failure |
| Your new launch file or config is "not found" | Missing `install(DIRECTORY ...)` in that package's `CMakeLists.txt` |
| Builds for you, fails on a clean checkout | A dependency is missing from `package.xml` or `find_package` |
| Confusing CMake errors after a refactor | `rm -rf build install log` and rebuild |
| `colcon test` says failed but not why | Run `colcon test-result --verbose` |
| `ros2 control list_controllers` is empty or inactive | Gazebo started too slowly. Raise the `TimerAction` periods in `unitree_go2_launch.py` |
| The robot collapses instead of standing | The effort controller did not activate. Same fix as above |
| Nav2 reports a valid path but the robot does not move | Something in the `cmd_vel` chain above is misconfigured. Check each topic with `ros2 topic hz` |
| SLAM drifts, or the map flickers and jumps | Two publishers on `map` to `odom`. Confirm `publish_map_odom_tf:=false` reached the simulator |
| slam_toolbox never produces a map | Check `/scan` is publishing. If empty, the converter is not seeing `/velodyne_points/points` |
| `/scan` publishes but every range is `inf` | The height band in `pointcloud_to_laserscan.yaml` is wrong for your world |
| Advice online mentions `gzserver` or `libgazebo_ros_*.so` | That is Gazebo Classic. Look for Gazebo Harmonic or `gz sim` instead |

### A note on Gazebo transport

The failure above is worth understanding, because everything about it points
the wrong way. Gazebo transport finds peers over UDP multicast. Under
`network_mode: host` it picks a host interface, and if your loopback has no
`MULTICAST` flag, which is common, no process can find the simulation server.

What you see is a Gazebo window that never responds, `create` retrying
"Requesting list of world names" until it times out, `/clock` never ticking, and
`ros2 control list_controllers` reporting no controller manager. It looks like
Gazebo failed to start. It did not: the server runs fine, and its own log shows
the simulation running. It is simply invisible, and `gz topic -l` returns
nothing at all, which is the quickest way to confirm it.

`GZ_IP=127.0.0.1` in `docker-compose.yml` pins discovery to loopback. That is
correct here because every node runs inside the one container. If you ever split
nodes across containers or machines, this needs revisiting.

If the defaul render engine is slow, you can try ogre engine (work better on pc with no GPU)
`export GZ_SIM_RENDER_ENGINE=ogre` and launch the simulation `ros2 launch go2_bringup sim.launch.py`