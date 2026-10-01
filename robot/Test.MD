# C++ tests

## What is tested

The `go2_self_exploration` package contains unit tests for the `FrontierExplorer`
algorithm in:

```text
ws/src/go2_self_exploration/test/test_frontier_explorer.cpp
```

The tests cover:

- frontier detection for valid and out-of-bounds cells;
- frontier discovery and clustering;
- centroid calculation, including an empty input;
- conversion from grid coordinates to world coordinates;
- selection of the nearest valid goal cell;
- the absence of a goal when no frontier exists;
- goal orientation toward the selected frontier;
- exclusion of banned goals;
- the existing utility and goal-selection behavior.

## Why these tests exist

Frontier selection is the decision-making core of autonomous exploration. A
regression there can make the robot select an obstacle, revisit a failed goal,
or stop exploring even though unknown space remains.

The tests are intentionally independent of Gazebo, Nav2, TF, and hardware. This
makes them deterministic and fast while checking the algorithm's inputs and
outputs directly. Integration behavior such as transforms, controllers, and
simulated motion must still be tested by running the robot stack separately.

## Run the tests

Start the ROS 2 container from the `robot/` directory:

```bash
docker compose up -d
```

Build the package and run its tests:

```bash
docker compose exec robot bash
cd /home/ws
colcon build --packages-select go2_self_exploration
colcon test --packages-select go2_self_exploration --event-handlers console_direct+
colcon test-result --verbose
```

For a fast iteration cycle, run only the test executable after building:

```bash
/home/ws/build/go2_self_exploration/test_frontier_explorer
```

A successful run reports all GoogleTest cases as passed and `colcon test-result`
reports no failures.