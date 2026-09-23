#!/usr/bin/env python3
"""Send the robot to one point, checking first that it can get there.

Nav2 refuses an impossible goal with error code 208 and no explanation, and on
a randomly generated world a coordinate picked from habit lands inside a crate
often enough that the planner looks broken when it is not. Given the world
file, this says which it is -- inside an obstacle, outside the arena, or walled
off -- before any goal is sent.

Works on the hand-written arena as readily as on a generated world.

Start a stack that includes Nav2 first, in another terminal:

    ros2 launch go2_bringup slam.launch.py randomize:=true

Then pick a point and drive to it:

    ros2 run go2_nav go_to.py --world /home/ws/worlds_generated/generated.sdf \
        --suggest
    ros2 run go2_nav go_to.py --world /home/ws/worlds_generated/generated.sdf \
        --x -2.0 --y -4.0

The world passed here is only used to check the point. Nothing verifies it is
the world Gazebo actually loaded, so pass the one that is running.
"""

import argparse
import sys
from xml.etree import ElementTree

from navigator import Navigator
import rclpy
from world_geometry import Floor


def point(text):
    """Parse an "X,Y" pair, for argparse."""
    try:
        x, y = (float(v) for v in text.split(","))
    except ValueError:
        raise argparse.ArgumentTypeError(
            f"expected two numbers separated by a comma, got {text!r}") from None
    return x, y


def build_parser():
    """Return the command line parser."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--x", type=float, help="goal x, in the map frame")
    parser.add_argument("--y", type=float, help="goal y, in the map frame")
    parser.add_argument("--world",
                        help="the .sdf currently running in Gazebo. Without "
                             "it the goal is sent unchecked, which is what the "
                             "physical robot needs.")
    parser.add_argument("--suggest", action="store_true",
                        help="print reachable points and exit. Pure geometry, "
                             "so it works before the simulation is up.")
    parser.add_argument("--from", dest="origin", type=point, default=(0.0, 0.0),
                        metavar="X,Y",
                        help="where to measure reachability from when "
                             "suggesting. Defaults to the spawn.")
    parser.add_argument("--timeout", type=float, default=120.0,
                        help="seconds to allow before cancelling the goal")
    return parser


def suggest(floor, origin):
    """Print reachable points, ready to paste back as arguments."""
    points = floor.waypoints(origin)
    if not points:
        print("go_to: no reachable point found; is --world the right file?",
              file=sys.stderr)
        return 1
    print(f"go_to: {len(points)} reachable points, from nearest to "
          f"({origin[0]:.1f}, {origin[1]:.1f}):")
    for x, y in points:
        print(f"  --x {x:.1f} --y {y:.1f}")
    return 0


def main(argv=None):
    """Check one point, then drive to it."""
    parser = build_parser()
    args = parser.parse_args(argv)

    floor = None
    if args.world:
        try:
            floor = Floor(args.world)
        except (OSError, ElementTree.ParseError, AttributeError, ValueError) as error:
            # A typo in the path, or a world this reader does not understand.
            # Either way a traceback is a poor way to say so.
            print(f"go_to: cannot read the world {args.world}: {error}",
                  file=sys.stderr)
            return 1

    if args.suggest:
        if floor is None:
            parser.error("--suggest needs --world")
        return suggest(floor, args.origin)

    if args.x is None or args.y is None:
        parser.error("give both --x and --y, or --suggest to see the options")

    rclpy.init()
    node = Navigator("go_to")
    try:
        if not node.wait_until_settled():
            print("go_to: the robot never settled; is the simulation running?",
                  file=sys.stderr)
            return 1

        # Reachability is asked from where the robot stands, not from the
        # spawn: it may already be somewhere a wall separates from the goal.
        here = node.position() or args.origin
        if floor is not None:
            ok, reason = floor.status(args.x, args.y, here)
            print(f"go_to: {reason}")
            # stdout is block buffered when redirected and stderr is not, so
            # without this the refusal below prints before its own reason.
            sys.stdout.flush()
            if not ok:
                print("go_to: refusing to send this goal. Run --suggest for "
                      "points that work.", file=sys.stderr)
                return 1

        outcome = node.go(args.x, args.y, args.timeout)
        print(f"go_to: ({args.x:.1f}, {args.y:.1f}) {outcome}")
        return 0 if outcome == "reached" else 1
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
