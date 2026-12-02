# Introduction to Robotics 2: Navigation with RRT

Second mini-project for the **Introduction to Robotics** course at Instituto Superior Técnico, 2024/2025.

Autonomous navigation for a **TurtleBot3** robot in **ROS**, with a **Rapidly-exploring Random Tree (RRT)** path planner written in **C++** as a plugin for the ROS navigation stack. We tested it in simulation and on the real robot in the classroom, sending it through a sequence of waypoints and testing how it avoids obstacles.

<p align="center">
  <img src="docs/classroom-waypoints.png" alt="Classroom map with the four waypoints" width="480">
</p>
<p align="center"><em>The classroom map, with the four waypoints the robot visits in order.</em></p>

## Course Objectives

- Recognise the main modules of a robotic system (perception, navigation, decision-making and task execution) and how they fit together
- Learn the main techniques for modelling, sensor processing, navigation and decision-making in robotics, applying artificial intelligence to build autonomous robots

## How It Works

**RRT global planner:** given the robot's position and a goal, the planner grows a tree of reachable points. At each step it picks a random point on the map, finds the closest node already in the tree, and extends the tree a short step (0.2 m) towards it, keeping the new point only if the way there is free. It stops as soon as a node gets close enough to the goal, then follows the tree back to the start to produce the path.

**Collision checking:** every new point and the segment leading to it are checked against the navigation **costmap**, so paths stay clear of walls and obstacles, with a safety margin.

**Integration with ROS:** the planner is a **global planner plugin** for `move_base`, so it slots into the standard navigation stack. The **DWA local planner** follows the path and reacts to obstacles in real time, and all costmap and planner settings live in `config/`.

**Experiments:**
- **Waypoint navigation:** a script sends the robot to four waypoints in turn around the classroom, and the robot's actual path is drawn in RViz for comparison.
- **Collision avoidance:** the robot is given goals with obstacles in the way, to test how it plans and replans around them.

The collision-avoidance run is recorded in `data/collision_avoidance.zip` as a rosbag.

## Running

Requires ROS 1 with the TurtleBot3 and navigation packages. This repository holds the files we wrote or changed inside the course's `rrt_planner` package (its `package.xml` and `CMakeLists.txt` aren't included). With the package built in a catkin workspace:

```bash
roslaunch rrt_planner rrt_turtlebot.launch     # navigation with RRT in simulation
roslaunch rrt_planner rrt_class_room.launch    # classroom map: visits the four waypoints and draws the actual path
```

## Repository Structure

```
src/        # RRT planner, its ROS plugin wrapper, collision detector, random number generator
include/    # Shared helpers
config/     # move_base, costmap, DWA and RRT planner parameters
launch/     # Simulation and classroom launch files
scripts/    # Waypoint navigation and the robot's actual path
rviz/       # RViz configurations
data/       # Classroom map and recorded runs (zipped rosbags)
```

## Authors

- João Fidalgo
- Tomás Cruz
