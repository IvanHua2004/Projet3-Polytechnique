# Random test environments

R.C.3: the world must be generatable at random, with at least three interior
walls, and two successive generations must differ visibly.

`slam.launch.py` and `exploration.launch.py` generate a new world each launch
unless `world:=` names one. `sim.launch.py` defaults to `arena.sdf`, and
`nav.launch.py` always uses it, since its map is of the arena.

## Testing it

**Simulator only.** Two launches, no container restart between them. That is the
R.C.3 demo:

```bash
ros2 launch go2_bringup sim.launch.py randomize:=true
ros2 launch go2_bringup sim.launch.py randomize:=true
```

**From the dashboard.** **Réinitialiser la simulation**, next to **Lancer la
mission** on the Robots page, relaunches
the full system (`docker compose up`) without restarting the container, on the
map the operator picks: **Nouvelle carte aléatoire**, a new random world, or
**Collines et dénivelé**, `tunnels.sdf` with the robots at its entrance
(-8.8, 14.4). Either way it drops `seed:=`, `world:=`, `world_init_x:=` and
`world_init_y:=` from `LAUNCH_ARGS`, since a spawn belongs to the world it was
chosen for. It needs rosbridge up; otherwise use `docker compose run --rm
reset`, which keeps the launch arguments.

**With mapping and Nav2.** `slam.launch.py` is random by default; `world:=`
maps a fixed file:

```bash
ros2 launch go2_bringup slam.launch.py
ros2 launch go2_bringup slam.launch.py world:=$(ros2 pkg prefix --share go2_sim_world)/worlds/arena.sdf
```

That is the whole stack: slam_toolbox builds the map as the robot drives, and
Nav2 plans on it. `SmacPlanner2D` runs with `allow_unknown: true`, so a goal
works immediately -- the robot does not have to explore the room first.

Pick the goal from the world, not from habit: a fixed coordinate lands inside a
random crate often enough to look like a planner bug. `go_to` picks for you,
and refuses a bad point instead of letting Nav2 answer `208` with no reason:

```bash
W=/home/ws/worlds_generated/generated.sdf
ros2 run go2_sim_tools go_to --world $W --suggest      # reachable points
ros2 run go2_sim_tools go_to --world $W --x -3.1 --y 0.5
```

```
go_to: (-3.10, 0.50) is reachable
go_to: (-3.1, 0.5) reached
```

A point it will not send, and why:

```
go_to: (-0.34, -2.49) is inside crate_4, or within the 0.35 m footprint the
       planner keeps around it
go_to: refusing to send this goal. Run --suggest for points that work.
```

It exits non-zero on anything but `reached`, so it scripts. `--world` only
chooses and checks the point; nothing confirms it is the world Gazebo loaded, so
pass the one that is running. Drop `--world` to send unchecked, which is what
the physical robot needs.

The same works on `arena.sdf`, and RViz's *2D Goal Pose* button and a raw
`ros2 action send_goal /navigate_to_pose ...` both still do the job unaided.

`nav.launch.py` pins `randomize` off. It loads `arena.yaml`, a map of
`arena.sdf`, so a random world would leave AMCL matching against somewhere else
with nothing in the logs to say so. To navigate a random world with a saved map,
tour it with `ros2 run go2_sim_tools map_world` first; to navigate one right now, use
`slam.launch.py` as above.

**Several robots.** `exploration.launch.py` passes every spawn point to the
generator. Started by hand, declare them yourself, or a robot at a fixed offset
lands inside an obstacle in about a third of worlds:

```bash
ros2 run go2_sim_world generate_world.py --spawn 0,0 --spawn 2.5,0 \
  --output /home/ws/worlds_generated/multi.sdf

ros2 launch go2_bringup world.launch.py world:=/home/ws/worlds_generated/multi.sdf
ros2 launch go2_bringup robot.launch.py namespace:=go2_1 world_init_x:=0.0
ros2 launch go2_bringup robot.launch.py namespace:=go2_2 world_init_x:=2.5
```

**Two worlds side by side**, to compare files, not windows:

```bash
ros2 run go2_sim_world generate_world.py --output /home/ws/worlds_generated/a.sdf
ros2 run go2_sim_world generate_world.py --output /home/ws/worlds_generated/b.sdf
```

## Keeping a world you like

The entrypoint rewrites `generated.sdf` at every container start, and
`randomize:=true` regenerates it too. Anything left at that one path is lost.

**Keep the seed**, not the file. It is in the header, and `seed:=` rebuilds that
world byte for byte on `sim.launch.py` and `slam.launch.py`:

```bash
grep -m1 seed /home/ws/worlds_generated/generated.sdf   # seed  243097215
ros2 launch go2_bringup slam.launch.py randomize:=true seed:=243097215
```

So the seed is the whole record: nine digits in an issue, a weekly report or a
`Tests.pdf` procedure let anyone reproduce your world exactly, with no file to
attach. `generate_world.py --seed N` writes it to disk if you need the file
itself. Any name other than `generated.sdf` survives restarts, but
`worlds_generated/` is gitignored, so it stays on your machine.

**To share one**, copy it into `go2_sim_world/worlds/`, which is tracked and
installed, then rebuild. It stops being a random world and becomes a fixture
like `arena.sdf` -- right for a reproducible demo, wrong for R.C.3, which asks
that the world be generatable on demand. Drop the "do not commit" line from its
header if you do.

## What the generator guarantees

Random placement alone seals off pockets, and an unreachable corner looks like a
planner fault for an hour before anyone suspects the world. So each candidate is
rasterised at 0.05 m and flood filled from the spawns, padded by the 0.35 m
robot radius, then rejected unless:

| | |
|---|---|
| Interior walls | at least 3, excluding the four bounds |
| Reachable | 100% of the free floor, from every declared spawn |
| Free area | at least 60 m² (`arena.sdf` has 83.6) |
| Spawn clearance | 1.5 m at each spawn |
| Obstacle separation | 1.2 m between any two free-standing obstacles |
| Wall separation | 1.1 m between parallel walls, the outer ones included |

The last one is not cosmetic. Flood fill walks around a pinch point, so a pair
of crates 0.4 m apart passes every check above, and the robot meets the problem
only when Nav2 declines a route through it. 1.2 m is `MIN_CORRIDOR`, the same
figure that keeps interior walls short of the far side, and it leaves 0.5 m of
traversable floor once both footprints are inflated. Obstacles may still sit
against a wall, which is realistic and worth testing.

Measured over 300 seeds, the median layout passes on the first try and the worst
took 13, against a cap of 200. Past the cap it exits non-zero and names the
constraint that kept failing. The separation costs almost nothing, because a
rejection re-rolls one shape rather than the layout: mean attempts went from 2.1
to 2.2. It spreads four obstacles from 3.08 m apart to 3.64 m on average.

Walls keep 1.1 m apart for the same reason: Nav2 keeps the robot's centre
0.35 m from each wall, and a robot that walked into a 0.9 m dead end could not
plan its way back out. With two spawns, 300 seeds took 2 attempts at the
median and 8 at worst.

## Why only boxes and cylinders

`pointcloud_to_laserscan.yaml` keeps returns between 0.30 m and 0.75 m above
`base_footprint`. An obstacle must reach about 0.8 m to be seen; below 0.30 m it
is solid but invisible, and the robot walks into something absent from the map.
Flat and convex faces give a steady return, while a sphere or a cone gives the
lidar a narrow arc that changes width with range, which SLAM smears. The
obstacles stay boxes and cylinders for that reason.

## Objects of interest and look-alikes

Each world also holds what the semantic map has to find
([semantic-map.md](semantic-map.md)): one extinguisher, one cone and one
cardboard box, each model drawn from its category's variants in `ARTIFACTS`,
plus `DISTRACTOR_COUNT` (2) look-alikes drawn from `DISTRACTORS`, a pool of two
chairs, a traffic barrel and a bin: the colours of the objects of interest on
other shapes. They
are `<include>`s of `go2_sim_world/models`, static, kept 0.3 m from the walls
and a corridor's width from everything else. Their collisions are boxes and
cylinders, so `go2_sim_tools` reads them as obstacles like the rest.

Everything is static: a 15 kg robot shifts anything that is not, which would
invalidate the no-contact measurement R.F.5 needs. Obstacles that move belong to
R.F.18.

