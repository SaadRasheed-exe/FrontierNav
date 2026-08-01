# Mobile Robot ROS 2 Project Overview

## Purpose
This workspace is a ROS 2-based mobile robot project for simulation, perception, SLAM, exploration, and navigation. It is organized as a multi-package ROS 2 workspace centered around a differential-drive robot operating in a Gazebo environment.

## High-level Goal
The project appears designed to demonstrate an autonomous mobile robot that can:
- spawn in a simulated world,
- publish/consume sensor data,
- build or use a map,
- detect frontiers or targets,
- plan a path,
- follow the path while avoiding obstacles,
- and visualize the robot and environment in RViz.

## Repository Structure
The workspace contains the following ROS 2 packages under src/:

- robot_bringup
  - Orchestrates the full startup sequence by launching simulation, world generation, robot spawn, SLAM, and visualization.

- robot_description
  - Defines the robot model using URDF/Xacro.
  - Contains the RViz configuration and display launch files.

- robot_simulation
  - Launches Gazebo and spawns the robot into the simulated environment.
  - Bridges clock, image, and LiDAR topics between Gazebo and ROS.

- robot_world
  - Provides the simulated maze world and procedural maze generation logic.
  - Includes world files and models used by Gazebo.

- robot_slam
  - Launches SLAM tooling (slam_toolbox) for mapping.

- robot_perception
  - Contains image-based target detection logic.
  - Publishes target positions from camera input.

- robot_control
  - Contains a simple target-following controller that turns the robot toward detected targets.

- robot_behaviours
  - Implements frontier-based exploration behavior.
  - Includes frontier detection, path generation, and path-following with obstacle avoidance.

## Core Robot Stack
The system is built around a typical autonomous navigation pipeline:

1. Simulation and world setup
   - Gazebo loads a maze world.
   - The robot is spawned with a differential-drive controller.
   - Sensor topics such as camera and LiDAR are bridged into ROS.

2. State estimation and mapping
   - robot_state_publisher publishes the robot TF tree.
   - slam_toolbox uses LiDAR data to build/update a map.

3. Perception
   - robot_perception listens to /camera/image_raw.
   - It extracts a target from the image and publishes /target_pos.

4. Control and navigation
   - robot_control listens to /target_pos and publishes velocity commands.
   - robot_behaviours performs more advanced exploration behavior using:
     - frontier detection from the occupancy grid,
     - path planning (A* style logic),
     - pure pursuit path following,
     - and obstacle-aware recovery behavior.

## Main Launch Workflow
The primary launch entry point is:
- src/robot_bringup/launch/bringup2.launch.py

It includes the following components in sequence:
- Gazebo simulation launch
- Maze world generation/spawn
- Robot spawn and sensor bridge setup
- SLAM launch
- RViz launch

## Key Nodes and Responsibilities
The project contains several ROS 2 nodes exposed through setup.py entry points.

### robot_behaviours
- frontier_detector
  - Subscribes to /map.
  - Detects frontier cells from the occupancy grid.
  - Publishes frontier-related visualization markers and candidate goal poses.

- path_generator
  - Subscribes to frontier centroid poses and the map.
  - Plans a path to the nearest reachable frontier using an A* planner.
  - Publishes /exploration_path.

- path_follower
  - Subscribes to /exploration_path and /scan.
  - Uses pure pursuit to follow the path.
  - Applies obstacle avoidance and recovery behavior when blocked.

### robot_perception
- target_finder
  - Subscribes to /camera/image_raw.
  - Detects the brightest region in the camera frame.
  - Publishes /target_pos.

- view
  - Visualizes camera frames and the current target.

### robot_control
- target_follower
  - Subscribes to /target_pos.
  - Publishes velocity commands to /diff_drive_controller/cmd_vel.

### robot_simulation
- Spawns the robot into Gazebo using ros_gz_sim and controller spawners.
- Creates the robot state publisher and bridges image/LiDAR topics.

## Important Topics
The system relies on a set of common ROS topics, including:
- /camera/image_raw
- /scan
- /map
- /frontier_centroids_pose
- /exploration_path
- /target_pos
- /diff_drive_controller/cmd_vel
- /clock

## Robot and Environment Model
- The robot is a two-wheel differential-drive robot with a simulated camera and LiDAR.
- The environment is a procedurally generated maze world.
- The maze generation logic is defined in robot_world/launch/maze.launch.py and uses a seeded random generator.

## Build and Run
From the workspace root, the typical build/run flow is:

```bash
colcon build
source install/setup.bash
ros2 launch robot_bringup bringup2.launch.py
```

## Notes for Future LLMs or Developers
- This is a research/demo-style ROS 2 project rather than a polished production stack.
- Several package descriptions are still placeholder TODOs in package.xml files.
- The robot_behaviours package is the most sophisticated part of the project and contains the exploration logic.
- The project mixes two navigation styles:
  - a simple perception-to-control pipeline (target_follower), and
  - a more advanced exploration pipeline (frontier detector + path planner + path follower).

## Recommended Mental Model
Think of this repository as a modular ROS 2 mobile-robot stack with three layers:
- Simulation and world layer: robot_simulation + robot_world + robot_description
- Sensing and mapping layer: robot_slam + robot_perception
- Decision and actuation layer: robot_control + robot_behaviours

## Suggested Context for an LLM
When answering questions about this repository, assume:
- It is a ROS 2 workspace for an autonomous mobile robot in simulation.
- The main runtime path is via robot_bringup and bringup2.launch.py.
- The most important packages for navigation/exploration are robot_behaviours and robot_slam.
- The robot uses Gazebo + ROS-GZ bridges plus RViz for visualization.
