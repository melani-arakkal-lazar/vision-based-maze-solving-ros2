<p align="center"><img src="assets/banner.svg" alt="Vision-Based Maze Solving" width="100%"></p>

> Autonomous navigation of a TurtleBot3 through an unknown maze in ROS 2 and Gazebo, combining LiDAR-based reactive control, SLAM mapping, graph-based A* planning and camera-based goal detection.

<p align="center"><img src="assets/maze-demo.gif" alt="TurtleBot3 driving through the lab maze" width="520"><br><sub>The real TurtleBot3 in the lab maze (2× speed)</sub></p>

## 🎯 The challenge
Navigate a previously unmapped maze reliably and fast, without the training overhead and instability of learning-based planners.

## 🧠 How the robot thinks

```mermaid
flowchart LR
    L[LiDAR scan] --> W[PD wall following]
    W --> J[Junction detection]
    J --> G[Topological graph]
    S[Cartographer SLAM] --> G
    G --> A[A* planner]
    C[Camera] --> O[OpenCV goal check]
    A --> F{Mission state machine}
    O --> F
    F --> M[cmd_vel to TurtleBot3]
```

- **Reactive control:** LiDAR-driven PD wall-following controller for exploring unknown corridors.
- **Dynamic waypoint discovery:** junctions detected from discontinuities in LiDAR range variance become topological graph nodes.
- **Mapping:** Cartographer SLAM builds an OccupancyGrid during exploration.
- **Graph synthesis:** Bresenham line-of-sight checks connect waypoints into a sparse topological graph (fewer than 30 nodes).
- **Planning:** A* search over the sparse graph instead of the full occupancy grid.
- **Perception:** OpenCV node with HSV colour segmentation on `/camera/image_raw` confirms the goal.
- **Mission logic:** finite state machine decoupling high-level mission logic from low-level control.

## 🧰 Stack
ROS 2 · TurtleBot3 · Gazebo · Cartographer SLAM · LiDAR · OpenCV · Python

## 📊 Results from the original project report (30 Gazebo runs)
| Metric | Grid A* | DWA | TD3 | **This system** |
|---|---|---|---|---|
| Avg. planning time (s) | 1.42 ± 0.15 | 0.28 ± 0.08 | 0.08 ± 0.02 | **0.04 ± 0.005** |
| Path length (m) | 14.2 ± 0.3 | 15.8 ± 0.9 | 16.5 ± 1.2 | **13.9 ± 0.2** |
| Total rotation (rad) | 18.4 ± 1.1 | 24.6 ± 2.8 | 32.1 ± 4.5 | **12.2 ± 0.6** |
| Deadlocks | 0 | 4 | 8 | **0** |

- Sub-50 ms path planning, about 35× faster than grid-based A*
- Search space reduced by more than 99.99% (24 ± 4 graph nodes vs. 40,000 grid cells)
- Zero deadlocks across 30 runs

## 💻 Code
A clean reimplementation (2026) of the method above as a ROS 2 Python package, written with AI assistance. It is not the originally submitted code, and the table above comes from the original report, not from this code.

```
maze_solver/maze_solver/wall_follower.py      LiDAR sectors + PD wall-following controller
maze_solver/maze_solver/junction_detector.py  junction / dead-end detection from open scan directions
maze_solver/maze_solver/topo_graph.py         waypoint graph, Bresenham line of sight, A*
maze_solver/maze_solver/goal_detector.py      OpenCV HSV goal detection
maze_solver/maze_solver/mission_node.py       ROS 2 node with the mission state machine
maze_solver/test/                             unit tests for all non-ROS logic
benchmark/graph_vs_grid.py                    graph A* vs grid A* timing on random mazes
```

### How it works
1. **EXPLORE:** the robot follows the right-hand wall with a PD controller on LiDAR distances. Wherever three or more directions are open (or at a dead end) it stores a waypoint.
2. **APPROACH:** when the camera sees the blue goal (HSV mask, largest blob), it steers to centre the blob and drives until the blob fills enough of the image.
3. **PLAN:** waypoints are connected wherever the straight line between them is free in the Cartographer map (Bresenham line of sight), and A* finds the shortest route back to the start on this small graph.
4. **EXECUTE:** the robot drives waypoint to waypoint along that path.

### Run (ROS 2 Humble, TurtleBot3)
```bash
cd ~/ros2_ws/src && git clone https://github.com/melani-arakkal-lazar/vision-based-maze-solving-ros2
cd ~/ros2_ws && colcon build --packages-select maze_solver && source install/setup.bash
export TURTLEBOT3_MODEL=burger_cam
ros2 launch turtlebot3_gazebo <maze_world>.launch.py
ros2 launch turtlebot3_cartographer cartographer.launch.py use_sim_time:=True
ros2 launch maze_solver maze.launch.py
```

### Tests and benchmark (no ROS needed)
```bash
cd maze_solver && python -m pytest test && cd ..
python benchmark/graph_vs_grid.py --size 25 --runs 30
```
Benchmark output from this code on 30 random 25×25 mazes: graph A* 0.24 ms vs grid A* 0.60 ms (about 2.5× faster), because the graph has about 430 waypoint nodes instead of about 1,250 free cells. Random mazes have many junctions; the gain grows with longer corridors.

*M.Sc. Intelligent Robotics, Deggendorf Institute of Technology (Campus Cham), 2026*
