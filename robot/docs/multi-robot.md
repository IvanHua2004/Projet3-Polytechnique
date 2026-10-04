# Running more than one robot

`sim.launch.py` is a world plus one robot. Those are separate launch files
underneath, because the world is a singleton: one physics server, and exactly
one publisher on `/clock`. Bridge the clock per robot and two bridges fight over
simulation time, which reads as a simulator running at half speed.

```bash
ros2 launch go2_bringup world.launch.py
ros2 launch go2_bringup robot.launch.py namespace:=robot1
ros2 launch go2_bringup robot.launch.py namespace:=robot2 world_init_x:=2.5
```

To start the world and several robots with one command, use
`multi_robot.launch.py`. Set `num_robots` to choose how many to spawn; their
namespaces and Gazebo model names are `go2_1`, `go2_2`, and so on. Robots start
2.5 m apart along X by default; `robot_spacing` and the initial position can be
overridden:

```bash
ros2 launch go2_bringup multi_robot.launch.py num_robots:=3
ros2 launch go2_bringup multi_robot.launch.py num_robots:=2 robot_spacing:=3.0
```

These multi-robot launches run Gazebo headless by default. Add `gui:=true` when
a working graphical display is available.

With `namespace:=robot1`, everything the robot owns moves under `/robot1/`:
topics, the Gazebo topics behind them, TF frames, and the controller manager.

| | |
|---|---|
| ROS topics | `/robot1/cmd_vel`, `/robot1/velodyne_points/points`, … |
| Gazebo topics | the same strings, set from the xacro |
| TF frames | `robot1/base_link`, `robot1/odom`, … |
| Controllers | `/robot1/controller_manager` |

The `map` **frame** stays global on purpose, as do `/clock`, `/tf` and
`/tf_static`. In autonomous exploration, each SLAM instance publishes its map
topic inside its robot namespace (for example `/go2_1/map`); the frame in each
map remains `map`. TF in particular: `tf2_ros` publishes on the absolute
`/tf`, so a namespace does not split it, and one tree with prefixed frames is
what we want — Nav2 and RViz can then see every robot at once. Two robots
produce one tree rooted at `map` with a branch each.

**The default is no namespace**, and that is deliberate: `namespace:=""`
reproduces the un-namespaced graph exactly for single-robot launches. The SLAM
and exploration launch files also accept per-robot namespaces.

Gazebo refuses two models with the same name. `robot_name` follows the namespace
unless you set it, so the commands above already give each robot its own.

## Driving them independently

Each robot listens on its own `/robotN/cmd_vel`, which is the whole point.

```bash
# one terminal per robot
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -r cmd_vel:=/robot1/cmd_vel
```

Teleop reads raw keypresses and only sends while its own window has focus, so
two of them let you drive each robot in turn, not both at once. Slow down before
driving, for the reason given under "Driving the robot" in the
[README](../README.md#driving-the-robot).

For genuinely simultaneous motion, publish directly:

```bash
ros2 topic pub -r 10 /robot1/cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.15}}" &
ros2 topic pub -r 10 /robot2/cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: -0.10}, angular: {z: 0.2}}" &
```

The Go2 is omnidirectional, so three fields matter. The ceilings are the gait
limits from `gait.yaml`, which CHAMP clamps to anyway:

| Field | Motion | Gait ceiling |
|---|---|---|
| `linear.x` | forward and back | 0.3 m/s |
| `linear.y` | strafe | 0.25 m/s |
| `angular.z` | turn on the spot | 0.5 rad/s |

`multi_robot.launch.py` only starts the shared world and the namespaced robot
simulation. It does not start SLAM, Nav2, or mission services. To run autonomous
missions independently, use `exploration.launch.py`, which starts those stacks
and a mission controller for each robot:

```bash
ros2 launch go2_bringup exploration.launch.py num_robots:=2
ros2 service call /go2_1/start_mission go2_msgs/srv/StartMission "{}"
ros2 service call /go2_2/start_mission go2_msgs/srv/StartMission "{}"
```

Each mission service controls only the robot named in its path. Wait until that
robot's Nav2 lifecycle nodes and `joint_group_effort_controller` are active
before starting its mission. See [Autonomous exploration](navigation.md#autonomous-exploration)
for startup checks and mission control.

## Checking the isolation is real

Namespacing fails quietly, so check it.

```bash
# nothing should leak out of a namespace, beyond the deliberately global names
ros2 topic list | grep -vE '^/(robot[0-9]+/|clock|tf|tf_static|parameter_events|rosout|diagnostics)'

# each robot needs its own Gazebo topics, not just its own ROS topics
gz topic -l | grep -E 'imu|velodyne|foot_contacts'

# sensor frame ids must match the TF frames, not the bare link names
ros2 topic echo /robot1/velodyne_points/points --once --field header
ros2 run tf2_tools view_frames          # one tree, one branch per robot

ros2 control list_controllers -c /robot1/controller_manager
```

Then the one that actually matters, because it is the failure everything else
only hints at: drive one robot and watch the other.

```bash
ros2 topic pub -r 10 /robot1/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.15}}"
ros2 topic echo /robot2/cmd_vel                       # must stay silent
ros2 topic echo /robot2/odom/ground_truth --once      # must not move
```

Measured on 16 September 2026: robot1 covered 1.26 m while robot2 moved 0.08 mm,
which is numerical noise, and `/robot2/cmd_vel` never carried a message.

## Why this took a patch to the description

Namespacing the ROS side alone is not enough, and the failure is quiet rather
than loud: both robots would still publish to the same Gazebo topics, and they
would simply move together.

The Gazebo topic names and the `gz_frame_id` values are baked into the xacro —
eleven topics across four files. Two robots spawned from one description
therefore shared `imu/data`, `velodyne_points`, the four foot contact sensors
and the rest. Patch 4 threads a `namespace` argument through the description so
each robot gets its own.

`gz_frame_id` matters just as much and is easier to miss.
`robot_state_publisher` has a `frame_prefix` parameter that turns URDF link
`velodyne` into TF frame `robot1/velodyne`, but Gazebo stamps the bridged sensor
message independently. Get one and not the other and the cloud arrives in a
frame TF never heard of, so no sensor transform resolves, and the symptom
surfaces in SLAM, far from its cause. Link and joint names themselves stay
unprefixed: Gazebo already scopes those by model name.

## Parameter files and the namespace trap

A parameter file keyed by a bare node name does not apply to that node inside
a namespace. `controller_manager:` matches `/controller_manager` and nothing
else; under `/robot1` the file is silently ignored in full.

This bit two vendored files. The EKF configs were the worse case: under a
namespace `footprint_to_odom_ekf` came up with `odom0` and `imu0` unset,
`frequency` back at the 30 Hz default and `two_d_mode` false, so it published
nothing at all while `odom/raw` fed it at 50 Hz. Nothing in the logs says "your
parameter file did not match".

All six parameter files on this path now use the `/**/` wildcard, which matches
both the bare and the namespaced node:

```yaml
/**/controller_manager:      # not  controller_manager:
  ros__parameters:
```

`gait.yaml`, `joints.yaml` and `links.yaml` already used `/**:`.
`ros_control.yaml` and the two `champ_base/config/ekf/*.yaml` did not, and now
do. Frame *names* inside the EKF files cannot be wildcarded, so
`robot.launch.py` overrides those three per robot instead of duplicating the
files.

If you add a parameter file, key it with `/**/` from the start.
