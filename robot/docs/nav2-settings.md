# Why the Nav2 settings are what they are

The measurements and reasons behind `go2_nav/config/nav2_params.yaml`, moved out of its comments. Each heading is the setting the note sat above.

## amcl

Nav2 parameters for the Unitree Go2.

Derived from the file nav2_bringup ships at
  /opt/ros/jazzy/share/nav2_bringup/params/nav2_params.yaml
Starting from that file rather than writing one by hand matters: Jazzy's
navigation_launch.py brings up collision_monitor, docking_server and
route_server as well, and a params file missing those sections leaves
collision_monitor listening on its default cmd_vel_raw, which nothing
publishes. The velocity chain
  controller -> cmd_vel_nav -> velocity_smoother -> cmd_vel_smoothed
             -> collision_monitor -> cmd_vel
is then broken and the robot never moves, with no error anywhere.

Changes against the shipped file, all marked in place:
  - robot_base_frame is base_footprint. That is the frame the CHAMP EKF
    chain publishes; the Nav2 default of base_link is not connected to the
    costmaps the way Nav2 expects.
  - Omni motion models for AMCL and MPPI, because the Go2 can strafe.
  - Velocity and acceleration limits well below the defaults, which assume a
    wheeled base and ask for accelerations a gait cannot produce.
  - robot_radius 0.35 for the Go2 footprint, against 0.22 for a TurtleBot.
  - Lidar ranges matched to the Velodyne and to the /scan produced by
    pointcloud_to_laserscan. Keep laser_min_range in step with range_min in
    pointcloud_to_laserscan.yaml.
  - enable_stamped_cmd_vel pinned false. See the note in controller_server.
  - inflation_radius 1.0 in both costmaps, for obstacles that appear
    during a mission. See the note in local_costmap.
  - The 3D cloud, 0.20 to 0.75 m, in both costmaps, out to 3 m locally and
    1.5 m globally, and an obstacle layer in place of the local voxel
    layer, for obstacles below the scan's band. See the note at the local
    costmap's plugins.


## amcl.set_initial_pose

Seed the filter at the spawn pose instead of waiting for a human.

Without this nav.launch.py cannot finish starting at all. AMCL refuses to
publish map->odom until it has an initial pose; the global costmap runs in
the map frame and blocks activating while that transform is missing; the
lifecycle manager gives planner_server 60 s and then aborts the whole
bringup with "Failed to bring up all requested nodes". The RViz "2D Pose
Estimate" click cannot rescue it, because bringup has already failed by
the time an operator gets there.

(0, 0, 0) is right because the simulator spawns the robot at
world_init_x/y = 0, 0 and the map was recorded from that same origin. An
operator can still override it from RViz afterwards, and R.C.2 wants the
whole system up from one command anyway.

## controller_server.general_goal_checker

Goal checker parameters
precise_goal_checker:
 plugin: "nav2_controller::SimpleGoalChecker"
 xy_goal_tolerance: 0.25
 yaw_goal_tolerance: 0.25
 stateful: True

## controller_server.general_goal_checker.yaw_goal_tolerance

Position only. R.F.6 says in so many words that there is no requirement
on final orientation ("Il n'y a aucun requis sur l'orientation finale"),
and neither exploration goals nor waypoints care which way the robot
ends up facing.

Leaving this at 0.25 rad actively broke navigation: the robot reached
a goal to within 0.15 m, could not settle the last few degrees of
heading, and sat there turning until the action timed out. Worse, it
stayed wedged for every goal sent afterwards. Anything >= pi accepts
any heading, which is what we mean.

## controller_server.FollowPath.vx_std

vx_std, and PathFollowCritic's weight below, were set together on
12 November 2026. As shipped, 0.2 here and 5.0 there, MPPI asked for a
median 0.16 m/s on open flat floor, whatever vx_max was, and the robot
made 0.13 to 0.16. At that speed a step is 3 cm long: up tunnels.sdf's
7 degree hills the robot made 0.08 m/s, trotting more than walking,
where told 0.25 directly it climbs them at 0.22. Halving this alone
changed nothing (0.15 asked), the critic at 15 alone gave 0.20, both
give 0.23 asked and 0.20 to 0.23 made: six legs of 6.4 m across a room
against three as shipped, the settings changed as the robot ran.

## controller_server.FollowPath.vx_max

Kept BELOW the gait limits in
unitree_go2_ros2/unitree_go2_sim/config/gait/gait.yaml
(0.3 x, 0.25 y, 0.5 yaw). CHAMP clamps anything above those, so asking
for more just makes Nav2 plan trajectories the robot cannot follow,
which surfaces as path tracking error and spurious "failed to make
progress".

Sitting exactly ON the ceiling is its own problem: a trot at full
commanded speed, especially with strafe and yaw applied at once, topples
the robot. That is not a crash we recover from, because there is no
get-up behaviour, and a robot on its back points the Velodyne at the
sky, so /scan goes to nonsense and the planner reports "no valid path"
for reasons that look nothing like the real cause. The README already
says the gait is much more stable slow.

Raised on 22 October 2026 from 0.2 and 0.35, two thirds of the
ceiling, to 0.25 and 0.45, still short of it and with strafing still
near zero. Over 24 obstacle_trial legs at each setting: no falls,
99th-percentile body tilt 6.0 deg before and 6.8 after, the
obstacle-free leg 10% quicker. Most of that comes from the yaw limit:
MPPI rarely commands the forward ceiling, its median is about 0.15 m/s
either way, but every leg starts with a turn. Raise the gait first if
you want more than this. (That median is 0.23 m/s since 12 November:
see vx_std above.)

## controller_server.FollowPath.transform_tolerance

How long MPPI waits for map->odom to reach the time it asks for before it
gives up on the goal ("Unable to transform goal pose into costmap
frame"). Raised on 3 December 2026 from 0.5 to 1.0, together with the
local costmap's below. With two robots the simulation ran at about 0.22x
real time, and slam_toolbox's map->odom came 0.32 to 0.48 s behind
odometry: at 0.5 one goal in a patrol aborted twice in 20 s, its retry
spent, so the checkpoint was skipped without a photo. See
docs/troubleshooting.md for slam_toolbox's own transform_timeout.

## local_costmap.local_costmap.transform_tolerance

How far behind the data map->odom may be before the controller server
refuses to check whether the goal is reached ("Transform data too old").
Unset, it was Nav2's 0.3 s, below every lag measured above, so each
one aborted the goal even when MPPI had coped. Kept equal to
FollowPath.transform_tolerance: raising one alone still aborts.

## local_costmap.local_costmap.plugins

An obstacle layer, not the voxel layer this used to be, fed the 3D cloud
as well as the scan, so obstacles below the scan's 0.30 m band are seen:
a low box in the lab, or another Go2's body.

The scan alone missed a 0.25 m box. The robot walked into it in all
three trials, held off only by the collision monitor, which does read
the cloud from 0.20 m. A voxel layer cannot take the cloud: it clears a
voxel only along an in-band ray, and floor returns are out of band, so
floor that a trotting body tilts into the band is marked and never
cleared. That left 155 to 260 lethal cells on open floor, and the robot
stalled in every trial. This 2D layer clears every cell a scan ray
crosses, so the same leak lasts one update: at most 7 cells, mostly
none. The cloud is in the global costmap too; see the note there.

## local_costmap.local_costmap.inflation_layer.inflation_radius

1.0, up from 0.55, for obstacles that appear during a mission (R.F.18).

MPPI's CostCritic steers by the cost gradient around an obstacle, and
with robot_radius 0.35 a 0.55 m radius left 0.20 m of it: cost fell
from about 138 straight to nothing at 0.55 m. A box dropped 1 m ahead
gave no signal until a sampled trajectory was nearly on it, and the
robot stood still for up to 1.7 s before turning. At 1.0 m the cost
reads 187, 138, 76 and 36 at 0.45, 0.55, 0.75 and 1.0 m, and the
longest stop fell to 0.8 s. Measured with obstacle_trial; the runs are
in docs/navigation.md. Keep it equal to the global one below, or the
path and MPPI disagree about how wide to pass.

## local_costmap.local_costmap.obstacle_layer.velodyne

The collision monitor's band, so the planner and the safety layer see
the same things. Do not lower min_obstacle_height: below 0.20 the
floor leaks in while trotting, for the reason given at min_height in
pointcloud_to_laserscan.yaml. obstacle_min_range clears the legs, as
range_min does there.

Every cloud here, the collision monitor's too, is the ground filter's:
the raw one walls in tunnels.sdf's hills, whatever the band. See
include/go2_nav/ground_filter.hpp.

## local_costmap.local_costmap.cliff_layer

Where cliff_guard has seen the ground end, so the planner goes round a
drop instead of being stopped at it again and again. `go2_nav::CliffLayer`,
not an ObstacleLayer: the lidar's rays cross a drop to the wall beyond
and would clear the marks at every scan, and with clearing off a false
edge stayed lethal for the whole mission. The layer marks what
cliff_guard remembers at its latest look, and nothing else.

## local_costmap.local_costmap.geofence_layer

The operator's safety zone (R.F.19), read from the state manager's
latched `geofence` topic: `go2_nav::GeofenceLayer`. While the robot's
whole body is inside the zone, a two-cell band along its edge is lethal
and the rest of the outside inscribed (253), which the planner and MPPI
refuse as they do lethal cells, so neither can take the robot out. Not
lethal everywhere: the inflation layer spreads from every lethal cell,
and a whole outside of them cost about 100 ms more per update of a
1700 x 900 map, against about 30 ms with the band. While its centre is
outside, the outside costs `cost_while_outside` instead: passable, so
the robot is never boxed in lethal cells and walks in by the shortest
way. In between (centre in, body across the line) the layer keeps what
it had, and the escape recovery drives a robot caught on the line
inwards. Before the inflation layer, so the line is inflated like a
wall. This rolling window is repainted whole at every update: it moves,
and SLAM moves the zone a little in `odom`. See docs/navigation.md,
"Safety zone".

`cost_while_outside: 200`: below the 253 that MPPI and the planner
treat as a collision, and high enough that the planner takes the
shortest way into the zone: with `cost_travel_multiplier` 2.0 a cell
outside costs 2.6 cells inside.

## global_costmap.global_costmap.obstacle_layer.velodyne

The cloud here as well as in the local costmap. With it only there,
the path still ran straight through a low box, MPPI stalled between
the path and the cost for up to 3 s, and 2 of 3 trials failed. With
it here the planner routes round, and all 3 passed at 0.9 m.

But only out to 1.5 m, where the local one reaches 3. This costmap
keeps every mark until a later ray crosses it, and over a long
exploration it kept two kinds of false ones: floor that a trotting
body tilts into the band, which takes range to rise 0.2 m, and the
other robot's body, marked as it walked and never seen again from
the next room. At 3 m they walled both robots off their frontiers:
6 of 27 goals reached on one random world, against 9 of 16 at 1.5 m
and 9 of 12 with the original parameters, on the same world. At
1.5 m a 0.25 m box is still routed round, 2 trials of 3 within the
bar and the third after a 1.5 s stop, against 1 of 3 with no cloud
here at all.

## global_costmap.global_costmap.cliff_layer

Where cliff_guard has seen the ground end, so the planner goes round a
drop instead of being stopped at it again and again. `go2_nav::CliffLayer`,
not an ObstacleLayer: the lidar's rays cross a drop to the wall beyond
and would clear the marks at every scan, and with clearing off a false
edge stayed lethal for the whole mission. The layer marks what
cliff_guard remembers at its latest look, and nothing else.

`keep_beyond: 2.5`: cliff_guard forgets an edge 3 m away, because its
odometry drifts, not because the ground came back. Kept here past
2.5 m, the planner does not route back across a ledge as soon as the
robot walks away from it. Nearer, cliff_guard would still have it: an
edge it no longer reports there is cleared.

## global_costmap.global_costmap.geofence_layer

The same layer and the same zone as in the local costmap: the planner
finds no path out of the zone. The zone is drawn in the shared `map`
frame and placed in the robot's own through TF. A new zone is told from
the message, not from where TF puts it, so a SLAM correction that moves
the zone under the robot does not reset the layer's mode.

## global_costmap.global_costmap.inflation_layer.inflation_radius

1.0, up from 0.55, matching the local costmap. Left at 0.55, the
replanned path skirted a new obstacle at 0.55 m while MPPI's wider
gradient pushed out further, and the robot passed as close as 0.44 m.
Matched, the median clearance went from 0.56 m to 0.89 m at the same
speed. Beyond the 0.35 m inscribed radius the cost is not lethal, so
start and goal checks are unchanged and the 1.2 m corridors of the
random worlds stay passable, through their middle.

## map_server

The yaml_filename does not need to be specified since it going to be set by defaults in launch.
If you'd rather set it in the yaml, remove the default "map" value in the tb3_simulation_launch.py
file & provide full path to map below. If CLI map configuration or launch default is provided, that will be used.
map_server:
  ros__parameters:
    yaml_filename: ""

## planner_server.GridBased

Cost-aware A* over the global costmap.

This replaces NavfnPlanner, which shipped with use_astar: false and was
therefore running Dijkstra, not A* at all. Navfn does have an A* mode,
but it is the less maintained of its two expansions and upstream does not
recommend it, so flipping that flag would have given us the name without
the better planner. SmacPlanner2D is Nav2's current cost-aware A* and is
already installed with the navigation2 metapackage.

SmacPlanner2D sets orientations only on the final approach, which suits
the MPPI controller configured above: its PathAlignCritic runs with
use_path_orientations: false and PathAngleCritic scores path positions.

## planner_server (previous NavfnPlanner reference)

Previous configuration, kept so the comparison is one edit away:
GridBased:
  plugin: "nav2_navfn_planner::NavfnPlanner"
  tolerance: 0.5
  use_astar: false
  allow_unknown: true

## behavior_server.escape

Drives a robot whose cell is inscribed out of it, where Nav2's own
recoveries refuse to move (go2_nav/src/escape.cpp). Done once the centre
is clearance from every lethal cell: robot_radius plus a margin, so the
planner's start is free again. No part of footprint, the Go2's
0.70 x 0.31 m, may come nearer an obstacle than floor unless already
nearer. lateral_speed is the smoother's limit sideways.

## collision_monitor.polygons

Safety zone. "approach" slows the robot so this zone never reaches an
obstacle within time_before_collision, stopping it short.

But once min_points are already inside the zone, approach holds the robot
still whatever it is told, turning and backing away included
(Polygon::getCollisionTime returns 0 and every velocity is scaled by it),
and Nav2's recoveries time out against it. The costmaps keep the robot's
centre only robot_radius (0.35 m) from a wall, so any part of the zone
reaching further can end up holding a wall, and then the robot is stuck.
It happened in the 1.05 m dead-end corridors random worlds make, which
frontier exploration sends the robots into: a 0.90 x 0.52 m rectangle
round the robot froze both robots for 7 and 10 minutes of a 15-minute run
(seed 829588262), and a 0.40 m circle while turning still froze one.

So the zone depends on the command and reaches past 0.30 m only in the
direction of travel. Driving forward, it is the team's margin, the Go2
(0.70 x 0.31 m) grown by 0.10 m, ahead only; reversing, the same behind
only. A wall ahead then stops the robot going forward but never stops it
turning or backing away, and a wall behind never stops it leaving.
Turning on the spot (forward speed within 0.03 m/s, as MPPI's turning
commands are), it is a 0.30 m circle, which a wall the costmap allows
cannot reach and which does not change as the robot turns.

## docking_server (example)

Dock instances
The following example illustrates configuring dock instances.
docks: ['home_dock']  # Input your docks here
home_dock:
  type: 'simple_charging_dock'
  frame: map
  pose: [0.0, 0.0, 0.0]
