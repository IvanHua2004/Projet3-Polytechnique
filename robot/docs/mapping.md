# Making a map

## Why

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
becomes the reference: map a world by hand or with `map_world`, then score an
autonomous run against it with `compare_maps`
([README](../README.md#map_world-vs-frontier-exploration)).

## How slam_toolbox actually builds it

SLAM is a chicken-and-egg problem: you need a pose to place a measurement on a
map, and you need a map to work out a pose. Odometry alone will not do, because
it drifts. Ours drifts badly: the EKF counted 2.85 m over a stretch the robot
really walked 4.26 m, a 33% shortfall, because a trotting gait slips.

slam_toolbox solves both at once with two pieces.

**Scan matching**, which is the localisation half. Odometry gives a starting
guess, then the matcher tries poses around it and keeps the one that makes the
current scan line up best with what is already known. It is brute force over a
window, not gradient descent:

```yaml
correlation_search_space_dimension: 0.5     # a 0.5 m window, so +/- 0.25 m
correlation_search_space_resolution: 0.01   # 1 cm steps
```

That window is a hard limit worth understanding. If odometry is wrong by more
than 0.25 m between two processed scans, the correct answer is outside the
search and the match fails silently. With `minimum_travel_distance: 0.3` (of
*odometry*, so about 0.45 m of real travel) our 33% error accumulates about 0.15
m per segment, leaving only 0.10 m of margin. That is why the map degrades on
long fast runs, and lowering `minimum_travel_distance` to 0.15 is the first
lever to pull.

**A pose graph**, which is the mapping half. Every processed scan becomes a node
holding a pose and that scan; edges hold the measured movement between nodes
plus its uncertainty. A Ceres solver finds the set of poses that best satisfies
every edge at once.

The payoff is **loop closure**. Drive a lap and come back: odometry says you are
1.5 m from where you started, but the lidar sees the same place. slam_toolbox
adds an edge between the first and last node, re-runs the solver, and the error
is spread back over the whole lap instead of piling up at the end. In RViz you
see the walls jump and straighten. The thresholds are deliberately strict,
because a false loop closure folds the map in half and is unrecoverable:

```yaml
do_loop_closing: true
loop_search_maximum_distance: 3.0       # only look for loops within 3 m
loop_match_minimum_chain_size: 10       # ten consistent scans, not one
loop_match_minimum_response_fine: 0.45  # 45% agreement minimum
loop_search_space_dimension: 2.0        # match within 1 m of where odometry says
```

The last one matters most in our worlds. Parallel corridors look the same to a
2D scan, and random worlds put them 1.4 m apart at the closest. With an 8 m
window a closure could match the corridor next door and move the robot there
for good: on the merged map it then stands in the other robot's version of the
neighbouring corridor. A 2 m window cannot reach it, and the lidar odometry
drifts about 1% of the distance walked, well inside 1 m.

**The occupancy grid is a by-product**, rebuilt from the graph every
`map_update_interval` (2.0 s here, so `/map` publishes at 0.5 Hz). For each
node, every lidar ray is traced: cells along the way become free, the hit cell
becomes occupied, cells never crossed stay unknown. Two consequences we hit for
real:

- an `inf` ray *clears* everything along its length, which is why the scan
  aliasing bug erased obstacles its neighbours had just marked;
- a bad scan stays in the graph, so its speckle reappears at every rebuild. It
  does not fade.

**Why `map` -> `odom` exists.** slam_toolbox never corrects odometry directly.
It lets `odom` -> `base_footprint` drift freely, because local controllers need
that edge smooth and continuous, and publishes the accumulated error as `map` ->
`odom`, which is free to jump on every loop closure. Measured at one instant:

| Transform | y | Published by |
|---|---|---|
| `odom` -> `base_footprint` | -2.85 m | the EKF, drifting |
| `map` -> `odom` | -1.32 m | slam_toolbox, the correction |
| `map` -> `base_footprint` | -4.15 m | the sum, the real pose |
| Gazebo ground truth | -4.26 m | |

This is also why the simulator's own static `map` -> `odom` publisher has to be
switched off: two publishers on one edge make the tree flicker.

**AMCL is the other half of the pair.** It is a particle filter, 500 to 2000
pose hypotheses scored against a map it cannot build, so it needs one. That is
exactly why it refuses to publish `map` -> `odom` without an initial pose: with
no starting point the particles are scattered and their mean is meaningless.

## How

Start the mapping stack on the arena, drive around with teleop until the map in
RViz looks complete, then save it from another shell:

```bash
ros2 launch go2_bringup slam.launch.py world:=$(ros2 pkg prefix --share go2_sim_world)/worlds/arena.sdf
```

Name the arena: without `world:=` the world is random, while `nav.launch.py`
always runs the arena.

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

```bash
# one robot (slam.launch.py), or the merged fleet map in exploration.launch.py: /map
ros2 run nav2_map_server map_saver_cli -f src/go2_nav/maps/my_map --ros-args -p save_map_timeout:=10.0

# exploration.launch.py: each robot also publishes its own SLAM map under /go2_N/map,
# while map_merger combines them onto /map
ros2 run nav2_map_server map_saver_cli -t /go2_1/map -f /home/ws/trials/maps/go2_1 --ros-args -p save_map_timeout:=10.0
ros2 run nav2_map_server map_saver_cli -t /go2_2/map -f /home/ws/trials/maps/go2_2 --ros-args -p save_map_timeout:=10.0
```

| Argument | Meaning |
|---|---|
| `-t /go2_1/map` | The map topic, `map` by default. In `exploration.launch.py`, `/map` is `map_merger`'s merged fleet map and `/go2_N/map` is robot `N`'s individual SLAM grid |
| `-f <path>` | Where to write, without extension, relative to the current directory: `<path>.pgm` (the image) and `<path>.yaml` (resolution, origin, thresholds) |
| `--ros-args -p save_map_timeout:=10.0` | Seconds to wait for the map, 2 by default. In a two-robot simulation a new process takes longer than that to find the map's publisher |
| `--fmt png` | Image format, `pgm` by default |
| `--mode trinary` | `trinary` (free, occupied, unknown; the default), `scale` or `raw` |
| `--free 0.25` `--occ 0.65` | Occupancy below which a cell is free, above which it is occupied. The two warnings `map_saver` prints are these defaults being applied |

The first command writes `my_map.pgm` and `my_map.yaml`. Commit both, then
rebuild `go2_nav` so the new files are installed, and navigate on it:

```bash
colcon build --packages-select go2_nav
ros2 launch go2_bringup nav.launch.py map:=src/go2_nav/maps/my_map.yaml
```

`arena.yaml` is already committed, recorded on the default world, so you do not
have to do any of this to try navigation. Redo it when the world changes.

AMCL is seeded at the spawn pose by `set_initial_pose` in `nav2_params.yaml`, so
you can send a goal straight away. Use RViz's "2D Pose Estimate" only to correct
it, not to start it. The comment above that parameter in `nav2_params.yaml` says
what happens without it.

**Two traps when saving.** The `colcon build` above is not optional:
`--symlink-install` links the files that existed when the package was last
built, so a map written afterwards sits in `src/` and is invisible to
`$(find-pkg-share go2_nav)`. Passing a path relative to `/home/ws`, as above,
works either way. And check the `image:` field in the saved `.yaml` is the bare
filename, not an absolute container path, or the map breaks on every other
machine.

`Failed to spin map subscription` means no map arrived in time. Check the topic
first: `ros2 topic list | grep map`. If the robot's map is missing from that list
while its SLAM runs, the session no longer lets new processes find the running
ones, which happened after hours of a two-robot run. `ros2 daemon stop` and try
again; if the map topic is still missing, relaunch the simulation. Save the
maps as soon as exploration ends.

## Looking at a saved map

```bash
eog robot/ws/src/go2_nav/maps/arena.pgm     # on the host, any viewer will do
```

White is free, black occupied, mid-grey unknown. Judging a map is a visual
comparison against the world it was recorded in, which is all R.F.8 asks for.
Two things to look for, both of which are normal:

- **Occlusion shadows.** Grey wedges trailing away from pillars and corners, on
  the far side from wherever the robot stood. No ray ever crossed them, so they
  stay unknown.
- **Unvisited regions.** `arena.pgm` as committed still has the south-west pocket
  and part of the north-east room unknown, because the run that produced it never
  went there. A map only fills in where the robot has actually been, which is the
  whole point of R.F.4.


## Lidar odometry

SLAM follows odometry along a corridor, where a 2D scan cannot measure
progress. CHAMP's leg odometry gave 0.65 to 1.05 of the distance walked,
depending on speed and terrain, so the maps of two robots drifted apart and
the merged map showed the same tunnel twice, or 5 m off at the far end of
`tunnels.sdf`.

`robot.launch.py` therefore runs `rko_lio` (lidar and IMU) on every robot with
a Velodyne, and `footprint_to_odom_ekf` takes x, y and yaw from it, with the
legs' velocities in between scans. Measured on 13 November 2026 against
Gazebo's ground truth: 0.99 to 1.01 of the distance on twelve Nav2 legs, and
the merged map of the whole 86 m network within about 0.5 m of the walls.
