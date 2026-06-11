# Waypoint Detection Mobile Robot using ROS 2

## Overview

This project implements an autonomous mobile robot system using **ROS 2** and **Gazebo** that can navigate through predefined waypoints while performing obstacle avoidance in a simulated environment. The system integrates robot modeling, waypoint navigation, obstacle detection, and robot control to demonstrate autonomous navigation capabilities.

## Features

* Autonomous waypoint navigation
* Waypoint visualization using RViz markers
* Obstacle detection and avoidance using LiDAR data
* Mobile robot simulation in Gazebo
* Real-time robot visualization in RViz
* Manual and autonomous robot control modes
* Custom robot description using URDF/Xacro
* Multiple simulation environments and worlds

---

## Workspace Structure

```text
waypoint_ws/
├── src/
│   ├── maze_robot_description/
│   ├── obstacle_avoid/
│   ├── obstacle_avoidance/
│   ├── robot_controller/
│   └── waypoint_detection/
├── build/
├── install/
└── log/
```

### Package Description

| Package                  | Description                                                                  |
| ------------------------ | ---------------------------------------------------------------------------- |
| `maze_robot_description` | Robot URDF/Xacro files, Gazebo worlds, launch files, and RViz configurations |
| `obstacle_avoid`         | C++ based obstacle avoidance implementation                                  |
| `obstacle_avoidance`     | Python-based obstacle detection and avoidance nodes                          |
| `robot_controller`       | Manual and autonomous robot control nodes                                    |
| `waypoint_detection`     | Waypoint generation, monitoring, and navigation modules                      |

---

## Technologies Used

* ROS 2 (Humble)
* Gazebo Classic
* RViz 2
* C++
* Python
* URDF/Xacro
* Colcon Build System

---

## System Architecture

1. The robot is spawned in the Gazebo simulation environment.
2. Waypoints are generated and visualized using RViz markers.
3. The waypoint navigator guides the robot toward target locations.
4. LiDAR data is continuously monitored for obstacle detection.
5. Obstacle avoidance algorithms modify the robot trajectory to prevent collisions.
6. The controller node publishes velocity commands to the robot.

---

## Installation

### Clone the Repository

```bash
git clone https://github.com/vansht9972-cloud/waypoint_detection_mobile_robot.git
cd waypoint_detection_mobile_robot
```

### Build the Workspace

```bash
colcon build
```

### Source the Workspace

```bash
source install/setup.bash
```

---

## Running the Project

### Launch Gazebo Simulation

```bash
ros2 launch maze_robot_description gazebo.launch.xml
```

### Launch Waypoint Navigation

```bash
ros2 launch waypoint_detection waypoint.launch.xml
```

### Run Obstacle Avoidance

#### C++ Implementation

```bash
ros2 run obstacle_avoid obstacle_avoidance_node
```

#### Python Implementation

```bash
ros2 run obstacle_avoidance obstacle_avoid_node
```

### Launch Robot Controller

```bash
ros2 run robot_controller controller_node
```

---

## Visualization

### RViz Visualization

```bash
rviz2
```

Load the provided RViz configurations:

```text
maze_robot_description/rviz/display.rviz
waypoint_detection/rviz/waypoint.rviz
```

---

## Simulation Worlds Available

* Empty World
* Maze World
* Obstacle World
* Wall World

These environments help evaluate navigation and obstacle avoidance performance under different scenarios.

---

## Future Improvements

* Integration with Nav2 Stack
* SLAM-based autonomous exploration
* Dynamic obstacle handling
* Path planning using A* or Dijkstra algorithms
* Hardware deployment on a real mobile robot platform

---

## Results

The system successfully demonstrates:

* Autonomous waypoint following
* Obstacle detection and avoidance
* Robot control in simulated environments
* Real-time monitoring using RViz and Gazebo

---

## Author

**Vansh Tyagi**

B.Tech Electronics and Communication Engineering Student

GitHub: https://github.com/vansht9972-cloud

---

## License

This project is licensed under the MIT License.
