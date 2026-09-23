#!/usr/bin/env python3
"""Send the robot to one point, checking first that it can get there."""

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

        here = node.position() or args.origin
        if floor is not None:
            ok, reason = floor.status(args.x, args.y, here)
            print(f"go_to: {reason}")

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
