# Maps

Saved occupancy grids go here, as a `.pgm` and a `.yaml` pair. Commit both.

Make one by running the mapping stack, driving the robot around until the map
looks complete in RViz, then saving from a second shell:

```bash
ros2 launch go2_bringup slam.launch.py
```

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

```bash
ros2 run nav2_map_server map_saver_cli -f src/go2_nav/maps/my_map
```

Then navigate on it:

```bash
ros2 launch go2_bringup nav.launch.py map:=src/go2_nav/maps/my_map.yaml
```

The `.yaml` records an absolute or relative path to the `.pgm` in its `image:`
field. If you move the pair, check that field still points at the right file.
