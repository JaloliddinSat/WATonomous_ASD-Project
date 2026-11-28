# Autonomous Navigation Stack (ROS2, C++)

A navigation system for a simulated differential-drive robot. You click a goal in Foxglove and the robot maps its surroundings from LiDAR, plans a safe route around obstacles and drives there on its own. Built in C++ with ROS2, Docker and Gazebo as my WATonomous Autonomous Software Division project.

<!-- Add a GIF of the robot driving to a goal in Foxglove here -->
<!-- <p align="center"><img src="docs/demo.gif" width="100%" alt="Robot navigating to a goal"></p> -->

## How it works

The stack is four ROS2 nodes that run in a continuous loop. Sense, map, plan, move, repeat.

```
/lidar ──> Costmap ──> /costmap ──> Map Memory ──> /map ──> Planner ──> /path ──> Control ──> /cmd_vel
                                        ^                       ^                    ^
                                        └──────── /odom/filtered (robot pose) ───────┘
```

Each node keeps its ROS code (subscribers, publishers, timers) in a `*_node.cpp` file and its algorithm in a separate `*_core.cpp` file, so the logic can be changed and tested without touching the ROS layer.

## What I built

### Costmap and obstacle inflation (`src/robot/costmap`)

This was my main focus. The node turns each LiDAR scan into a 300 × 300 occupancy grid at 0.1 m per cell (a 30 m × 30 m area around the robot).

- Filters out invalid readings, including infinite ranges and anything outside the sensor's valid range
- Converts each beam from polar to Cartesian coordinates and marks the matching cell as an obstacle, with bounds checks on every write
- Inflates obstacles with a circular 1.5 m radius and a linear cost falloff, so cells closer to a wall cost more. Where inflation zones overlap, the higher cost wins, and real obstacles are never downgraded

Inflation is what keeps the robot from scraping walls. The planner treats the robot as a point, so without it, routes would hug obstacles closely enough for the robot's body to clip them.

### Global map memory (`src/robot/map_memory`)

A single scan only shows what the robot can see right now. This node builds a persistent global map so the robot remembers obstacles it has driven past.

- Converts the robot's quaternion orientation to a yaw angle
- Rotates and translates every local costmap cell into world coordinates using the robot's pose
- Merges each update into the global map, keeping the higher cost where cells overlap, and publishes it at 4 Hz

### Cost-aware A* planner (`src/robot/planner`)

Finds a path from the robot to the goal on the global map and replans at 2 Hz as the map changes.

- Min-heap priority queue with a Euclidean distance heuristic on a 4-connected grid
- Only true obstacles are blocked. Inflated cells add a traversal penalty instead, so the planner will take a slightly longer route for more clearance but can still fit through narrow gaps
- Rebuilds the path from parent pointers and publishes it as a `nav_msgs/Path`, then stops planning once the robot is within 0.5 m of the goal

Making inflated cells expensive rather than impassable was a key fix. My first version blocked every inflated cell, which made narrow passages impossible to plan through.

### Velocity controller (`src/robot/control`)

Turns the path into velocity commands at 10 Hz.

- Tracks waypoints in order and advances once the robot is within 0.25 m
- Steers with a proportional controller on heading error, normalized to the shortest turn and clamped to ±1 rad/s
- Scales forward speed with heading error. The robot turns in place when badly misaligned, slows down while correcting and drives at full speed when lined up

## Problems I debugged

- **Robot driving too close to walls.** Fixed by tuning the inflation radius and adding graded obstacle penalties to A*.
- **Obstacles showing up in the wrong place or moving with the robot.** Traced to the local-to-global transform. I fixed the yaw extraction and the rotation and translation math until obstacles stayed fixed along the walls as the robot moved.
- **Robot oscillating left and right.** Reduced by normalizing heading error, limiting angular velocity and slowing forward speed during corrections.

I tested everything end to end in Gazebo and used Foxglove to check the scans, costmap, global map, planned path and robot motion at each stage.

## What I'd improve next

- Replace brute-force inflation with a distance transform for speed
- Add 8-directional A* and path smoothing for less angular routes
- Swap the waypoint controller for a lookahead controller like Pure Pursuit
- Use ray tracing so the map tracks free and unknown space separately
- Add automated tests for the coordinate transforms and planner

## Built with

C++, ROS2 Humble, Docker, Gazebo, Foxglove, CMake, colcon

The Docker setup, simulator, message definitions and launch files came from the WATonomous template. The four navigation nodes are my work.
