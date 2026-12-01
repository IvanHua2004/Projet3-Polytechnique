# Running more than one robot

`sim.launch.py` is a world plus one robot. Those are separate launch files
underneath, because the world is a singleton: one physics server, and exactly
one publisher on `/clock`. Bridge the clock per robot and two bridges fight over
simulation time, which reads as a simulator running at half speed.

```bash
ros2 launch go2_bringup world.launch.py
ros2 launch go2_bringup robot.launch.py namespace:=go2_1
ros2 launch go2_bringup robot.launch.py namespace:=go2_2 world_init_x:=2.5
```

To start the world and several robots with one command, use
`multi_robot.launch.py`. Set `num_robots` to choose how many to spawn; their
namespaces and Gazebo model names are `go2_1`, `go2_2`, and so on. Robots start
2.5 m apart along X by default; `robot_spacing` and the initial position can be
overridden:

```bash
ros2 launch go2_bringup multi_robot.launch.py num_robots:=2
ros2 launch go2_bringup multi_robot.launch.py num_robots:=2 robot_spacing:=3.0
```

`exploration.launch.py` opens the Gazebo GUI by default; add `gui:=false` to run
it headless. `multi_robot.launch.py` runs headless by default; add `gui:=true`
when a working graphical display is available.

With `namespace:=go2_1`, everything the robot owns moves under `/go2_1/`:
topics, the Gazebo topics behind them, TF frames, and the controller manager.

| | |
|---|---|
| ROS topics | `/go2_1/cmd_vel`, `/go2_1/velodyne_points/points`, … |
| Gazebo topics | the same strings, set from the xacro |
| TF frames | `go2_1/base_link`, `go2_1/odom`, … |
| Controllers | `/go2_1/controller_manager` |

The `map` **frame** stays global on purpose, as do `/clock`, `/tf` and
`/tf_static`. TF in particular: `tf2_ros` publishes on the absolute `/tf`, so a
namespace does not split it, and one tree with prefixed frames is what we
want — Nav2 and RViz can then see every robot at once. Two robots produce one
tree rooted at `map` with a branch each.

In autonomous exploration each robot also runs its own SLAM, and each SLAM
starts its map at its own robot's start pose. Those maps therefore live in
per-robot frames, `go2_1/map`, `go2_2/map`, published on `/go2_1/map` and so on.
`slam.launch.py` attaches each one to the shared `map` with a static transform
at the robot's spawn pose (`world_init_x`, `world_init_y`,
`world_init_heading`), which `exploration.launch.py` passes along. Without it,
every robot would be drawn at the origin of `map`, on top of each other in
RViz while Gazebo shows them metres apart. The tree is:

```
map -> go2_N/map -> go2_N/odom -> go2_N/base_footprint -> go2_N/base_link
```

`exploration.launch.py` also starts `map_merger` (`go2_nav`), which places each
robot's `/go2_N/map` into the shared `map` frame using `/tf_static` and
publishes the combined `OccupancyGrid` on `/map` at 1 Hz (consumed by
`frontier_explorer_node` and forwarded by `rosbridge` to the ground station).
Where two robots map the same place, the grids align cleanly thanks to
`rko_lio` lidar-inertial odometry ([mapping.md](mapping.md#lidar-odometry)).

Each robot knows where the others are from the shared TF tree, and
`robot_scan_filter` uses it to split its `scan` in two, treating every
other robot as a 0.7 m safety disc (its body plus a margin):

- `scan_slam`, for SLAM: beams ending in a disc read as no return.
  slam_toolbox keeps every scan in its map, so a robot seen standing somewhere
  would otherwise stay there as an obstacle after it left.
- `scan_nav`, for Nav2's costmaps and collision monitor: beams crossing a disc
  stop at its edge. The lidar barely sees a Go2, whose body (about 0.16 to
  0.28 m) sits under the scan's 0.30 m band, so without the disc the robots
  would not avoid each other.

The disc is only as accurate as the two robots' SLAM estimates, so the
collision monitor also reads the 3D cloud from 0.20 m up, which does see a
Go2's body at close range. Its safety zone is the robot grown by 0.10 m, ahead
when driving forward and behind when reversing; in `approach` mode the robot
slows so that zone never reaches an obstacle, and
stops short of it. Measured on 5 October 2026 with a 0.15 m margin, `go2_1`
driven straight at a standing `go2_2` stopped 1.07 m from it, centre to centre.
Both costmaps read the cloud too, so Nav2 plans round the other robot's body:
`go2_1`, sent through `go2_2`'s spot, passed 1.42 m away (22 October 2026).
Sent head-on at each other three times, they passed 1.26 to 2.12 m apart with
no stop or fall (24 October). Once, `go2_1` then could not plan its last 0.9 m,
apparently because `go2_2`'s body was left in its SLAM map.

`exploration.launch.py` passes each robot the others' namespaces through
`slam.launch.py`'s `other_robots`; with one robot the filter does not run.

**The default is no namespace**, and that is deliberate: `namespace:=""`
reproduces the un-namespaced graph exactly for single-robot launches. The SLAM
and exploration launch files also accept per-robot namespaces.

Gazebo refuses two models with the same name. `robot_name` follows the namespace
unless you set it, so the commands above already give each robot its own.

## Driving them independently

Each robot listens on its own `/go2_N/cmd_vel`, which is the whole point.

```bash
# one terminal per robot
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -r cmd_vel:=/go2_1/cmd_vel
```

Teleop reads raw keypresses and only sends while its own window has focus, so
two of them let you drive each robot in turn, not both at once. Slow down before
driving, for the reason given under "Driving the robot" in the
[README](../README.md#driving-the-robot).

For genuinely simultaneous motion, publish directly:

```bash
ros2 topic pub -r 10 /go2_1/cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.15}}" &
ros2 topic pub -r 10 /go2_2/cmd_vel geometry_msgs/msg/Twist \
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

`start_mission` and `stop_mission` come from `node_controller`, which starts
with the web bridge (`web_bridge:=true`, the default) and forwards to
`state_manager_node` (`go2_state_manager`). Without `node_controller`, call the
state manager directly: `/go2_1/mission_manager/start` with
`"{robot_id: go2_1}"` (and `/go2_1/return_home`, `/go2_1/identify`,
`/go2_1/follow_trajectory`, `/go2_1/set_geofence` are always served directly by
`state_manager_node`).

Each mission service controls only the robot named in its path. Wait until that
robot's Nav2 lifecycle nodes and `joint_group_effort_controller` are active
before starting its mission. See [Autonomous exploration](navigation.md#autonomous-exploration)
for startup checks and mission control.

## Checking the isolation is real

Namespacing fails quietly, so check it.

```bash
# nothing should leak out of a namespace, beyond the deliberately global names
ros2 topic list | grep -vE '^/(go2_[0-9]+/|clock|tf|tf_static|parameter_events|rosout|diagnostics)'

# each robot needs its own Gazebo topics, not just its own ROS topics
gz topic -l | grep -E 'imu|velodyne|foot_contacts'

# sensor frame ids must match the TF frames, not the bare link names
ros2 topic echo /go2_1/velodyne_points/points --once --field header
ros2 run tf2_tools view_frames          # one tree, one branch per robot

ros2 control list_controllers -c /go2_1/controller_manager
```

Then the one that actually matters, because it is the failure everything else
only hints at: drive one robot and watch the other.

```bash
ros2 topic pub -r 10 /go2_1/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.15}}"
ros2 topic echo /go2_2/cmd_vel                       # must stay silent
ros2 topic echo /go2_2/odom/ground_truth --once      # must not move
```

Measured on 16 September 2026, when the namespaces were still named `robot1`
and `robot2`: the driven robot covered 1.26 m while the other moved 0.08 mm,
which is numerical noise, and the other robot's `cmd_vel` never carried a
message.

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
`velodyne` into TF frame `go2_1/velodyne`, but Gazebo stamps the bridged sensor
message independently. Get one and not the other and the cloud arrives in a
frame TF never heard of, so no sensor transform resolves, and the symptom
surfaces in SLAM, far from its cause. Link and joint names themselves stay
unprefixed: Gazebo already scopes those by model name.

## Why the leg controller is not the stock one

Namespaces separate the robots' topics, but every robot's `controller_manager`
still lives in the one Gazebo process, and Gazebo updates them in parallel. The
stock `JointTrajectoryController` reorders each incoming trajectory through a
function-local `static` buffer (`sort_to_local_joint_order`), which every
instance in a process shares. With two robots receiving leg commands at 200 Hz,
each one's joint targets regularly came out holding the other's: identifying
one robot made both wiggle, and each robot's gait leaked into the other's.

Nothing on the ROS graph shows it. Each `joint_trajectory` topic carries only
its own robot's commands; the mixing happens after delivery. What gives it away
is that freezing one robot's `quadruped_controller_node` (`kill -STOP`) makes
the other robot's disturbance vanish.

Patch 5 points `ros_control.yaml` at
`go2_controller/SerializedJointTrajectoryController`, the same controller with
its `update()` behind a process-wide mutex
(`go2_controller/src/serialized_joint_trajectory_controller.cpp`).

It also changes the controller's clock. Gazebo calls `update()` once per 4 ms
of simulated time, but the `controller_manager` passes it the time of its ROS
clock, which follows the `/clock` bridge, a separate process. When that bridge
stalls, on a loaded machine or when a `ros2` command joins the graph, every
robot's legs keep their last torques while the bodies keep moving. When
`/clock` catches up, the controller time leaps 100 ms or more and the PID kicks
the legs. All the robots then fall at the same moment, mostly onto their backs.
Freezing the bridge for 0.3 s (`kill -STOP`) knocked a walking robot over 5
times in 6 with the stock time, and never in 21 tries with this one, which
counts control periods instead.

Drop the class only once `ros2_controllers` removes that `static` and the
`controller_manager` passes Gazebo's time to its controllers.

## Parameter files and the namespace trap

A parameter file keyed by a bare node name does not apply to that node inside
a namespace. `controller_manager:` matches `/controller_manager` and nothing
else; under `/go2_1` the file is silently ignored in full.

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
