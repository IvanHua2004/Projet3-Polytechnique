#!/usr/bin/env python3
r"""Tour a world with Nav2 goals and save the map that comes out.

Navigating a generated world with a pre-recorded map needs a map of that world,
and somebody has to drive. This picks waypoints spread over the reachable floor,
sends each one to Nav2, then calls map_saver_cli. For a single goal rather than
a tour, use go_to.py.

It stamps the world it toured into the saved .yaml as a comment. nav.launch.py
reads that stamp and refuses to start on a mismatch, because AMCL localising
against a map of somewhere else fails silently.

Run slam.launch.py first, in another terminal:

    ros2 launch go2_bringup slam.launch.py randomize:=true
    ros2 run go2_nav map_world.py --world /home/ws/worlds_generated/generated.sdf \\
        --output src/go2_nav/maps/generated
"""

import argparse
import os
import subprocess
import sys

from navigator import Navigator
import rclpy
from world_geometry import Floor


def stamp(map_yaml, world):
    """Record which world a map was toured on, as a comment map_server ignores."""
    with open(map_yaml) as handle:
        body = handle.read()
    with open(map_yaml, "w") as handle:
        handle.write(f"# world: {os.path.abspath(world)}\n")
        handle.write("# Written by go2_nav/scripts/map_world.py. nav.launch.py\n"
                     "# refuses to start if the world it is given disagrees.\n")
        handle.write(body)


def main(argv=None):
    """Tour the world, then save the map."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--world", required=True,
                        help="the .sdf currently running in Gazebo")
    parser.add_argument("--output", required=True,
                        help="map basename, without .pgm or .yaml")
    parser.add_argument("--goal-timeout", type=float, default=120.0,
                        help="seconds to allow per waypoint")
    args = parser.parse_args(argv)

    points = Floor(args.world).waypoints()
    if len(points) < 3:
        print(f"map_world: only {len(points)} waypoints in {args.world}; "
              "the world is too cramped to tour", file=sys.stderr)
        return 1
    print(f"map_world: {len(points)} waypoints")

    rclpy.init()
    node = Navigator("map_world")
    if not node.wait_until_settled():
        print("map_world: the robot never settled; is the simulation running?",
              file=sys.stderr)
        rclpy.shutdown()
        return 1

    reached = 0
    for index, (x, y) in enumerate(points, 1):
        outcome = node.go(x, y, args.goal_timeout)
        print(f"  {index:2d}/{len(points)}  ({x:5.1f}, {y:5.1f})  {outcome}")
        sys.stdout.flush()
        if outcome == "reached":
            reached += 1
        if outcome == "fell":
            print("map_world: the robot is down, stopping the tour",
                  file=sys.stderr)
            break
    rclpy.shutdown()

    # Partial coverage still saves: an incomplete map beats no map, and the
    # count below says how much of the tour actually happened.
    print(f"map_world: {reached}/{len(points)} waypoints reached, saving")
    # map_saver_cli defaults to a 2 s wait, and slam_toolbox republishes /map
    # only every map_update_interval, also 2 s. The race is roughly even, and
    # losing it throws away the whole tour, so ask for longer.
    saved = subprocess.run(
        ["ros2", "run", "nav2_map_server", "map_saver_cli", "-f", args.output,
         "--ros-args", "-p", "save_map_timeout:=15.0"],
        check=False)
    if saved.returncode != 0:
        print("map_world: map_saver_cli failed", file=sys.stderr)
        return 1

    stamp(f"{args.output}.yaml", args.world)
    print(f"map_world: wrote {args.output}.pgm and {args.output}.yaml")
    print(f"  navigate it with:\n"
          f"    ros2 launch go2_bringup nav.launch.py \\\n"
          f"      world:={os.path.abspath(args.world)} map:={args.output}.yaml")
    return 0


if __name__ == "__main__":
    sys.exit(main())
