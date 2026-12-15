# Vision-Based Maze Solving with AI Path Planning (ROS 2)

Autonomous navigation of a TurtleBot3 through an unknown maze in ROS 2 and Gazebo, combining LiDAR-based reactive control, SLAM mapping, graph-based A* planning and camera-based goal detection.

## Goal
Navigate a previously unmapped maze reliably and fast, without the training overhead and instability of learning-based planners.

## Methods
- **Reactive control:** LiDAR-driven PD wall-following controller for exploring unknown corridors.
- **Dynamic waypoint discovery:** junctions detected from discontinuities in LiDAR range variance become topological graph nodes.
- **Mapping:** Cartographer SLAM builds an OccupancyGrid during exploration.
- **Graph synthesis:** Bresenham line-of-sight checks connect waypoints into a sparse topological graph (fewer than 30 nodes).
- **Planning:** A* search over the sparse graph instead of the full occupancy grid.
- **Perception:** OpenCV node with HSV colour segmentation on `/camera/image_raw` confirms the goal.
- **Mission logic:** finite state machine decoupling high-level mission logic from low-level control.

## Tools
ROS 2 · TurtleBot3 · Gazebo · Cartographer SLAM · LiDAR · OpenCV · Python

## Results (30 Gazebo runs)
| Metric | Grid A* | DWA | TD3 | **This system** |
|---|---|---|---|---|
| Avg. planning time (s) | 1.42 ± 0.15 | 0.28 ± 0.08 | 0.08 ± 0.02 | **0.04 ± 0.005** |
| Path length (m) | 14.2 ± 0.3 | 15.8 ± 0.9 | 16.5 ± 1.2 | **13.9 ± 0.2** |
| Total rotation (rad) | 18.4 ± 1.1 | 24.6 ± 2.8 | 32.1 ± 4.5 | **12.2 ± 0.6** |
| Deadlocks | 0 | 4 | 8 | **0** |

- Sub-50 ms path planning, about 35× faster than grid-based A*
- Search space reduced by more than 99.99% (24 ± 4 graph nodes vs. 40,000 grid cells)
- Zero deadlocks across 30 runs

## Source code
ROS 2 packages and launch files: [silpa-nk/case-study](https://github.com/silpa-nk/case-study)

*M.Sc. Intelligent Robotics, Deggendorf Institute of Technology (Campus Cham), 2026*
