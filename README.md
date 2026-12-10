# Autonomous Warehouse Mobile Robot (AMR)

![ROS2](https://img.shields.io/badge/ROS2-Jazzy-blue)
![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-orange)
![Python](https://img.shields.io/badge/Python-3.12-blue)
![Ubuntu](https://img.shields.io/badge/Ubuntu-24.04-orange)
![License](https://img.shields.io/badge/License-Apache%202.0-green)

## 1. Project Overview

An autonomous differential-drive mobile robot developed
for warehouse environments using ROS 2, Gazebo and Nav2.

The project implements a complete autonomous robotics
pipeline, including robot modelling, sensor integration,
SLAM, frontier-based exploration, localization, path
planning, collision avoidance and priority-based
warehouse task management.

The robot can autonomously explore an unknown warehouse,
generate an occupancy grid map, localize itself within
the saved map and execute simulated logistics missions.
## Project Demonstration

### Warehouse Simulation

![Warehouse Simulation](docs/screenshots/warehouse_simulation.png)

### Occupancy Grid Mapping

![Warehouse Mapping](docs/screenshots/warehouse_mapping.png)

### Autonomous Navigation

![Autonomous Navigation](docs/screenshots/autonomous_navigation.png)

### Custom A* Path Planning

![Custom A* Planning](docs/screenshots/custom_astar_planning.png)

### Warehouse Mission Results

![Mission Results](docs/screenshots/mission_results.png)

## 2. Project Objectives

- Develop a differential-drive mobile robot from scratch.
- Integrate LiDAR, odometry and coordinate transformations.
- Implement autonomous warehouse exploration.
- Generate and save occupancy grid maps using SLAM.
- Optimize frontier exploration performance.
- Implement a custom A* path planning algorithm.
- Execute autonomous warehouse logistics missions.
- Evaluate system performance using quantitative metrics.

## 3. Key Features

- Custom URDF robot model
- Gazebo warehouse simulation
- 360-degree LiDAR integration
- ROS 2 and Gazebo communication bridge
- TF2 coordinate transformation system
- Autonomous SLAM using SLAM Toolbox
- Custom frontier-based exploration
- Reachability and obstacle clearance analysis
- Automatic map saving
- AMCL localization
- Nav2 autonomous navigation
- Custom A* global path planner
- Custom path execution using Nav2 FollowPath
- Sequential waypoint navigation
- Priority-based warehouse task scheduling
- Finite state machine for mission management
- Navigation retry and timeout handling
- Collision monitoring
- Real-time performance monitoring

## 4. Technology Stack

| Technology | Application |
|---|---|
| ROS 2 Jazzy | Robotics middleware |
| Gazebo Harmonic | Physics-based simulation |
| RViz2 | Robot and sensor visualization |
| Python | Custom robotics algorithms |
| URDF | Robot modelling |
| SDF | Warehouse environment |
| SLAM Toolbox | Mapping |
| Nav2 | Autonomous navigation |
| AMCL | Robot localization |
| TF2 | Coordinate transformations |
| A* | Global path planning |
| DWB | Local trajectory control |
| Git | Version control |

## 5. System Architecture

```mermaid
flowchart TD
    A[Gazebo Warehouse Simulation]
    B[ROS-Gazebo Bridge]
    C[LiDAR]
    D[Odometry and TF]
    E[SLAM Toolbox]
    F[Occupancy Grid Map]
    G[Frontier Explorer]
    H[AMCL Localization]
    I[Nav2 Navigation Stack]
    J[Custom A* Planner]
    K[Custom Path Follower]
    L[Warehouse Task Manager]
    M[Velocity Smoother]
    N[Collision Monitor]
    O[Performance Monitor]

    A --> B
    B --> C
    B --> D
    C --> E
    D --> E
    E --> F
    F --> G
    G --> I
    F --> H
    C --> H
    D --> H
    H --> I
    F --> J
    D --> J
    J --> K
    K --> I
    L --> I
    I --> M
    M --> N
    N --> B
    D --> O
```

Mapping and saved-map localization operate in separate
launch modes.

## 6. Robot Specifications

| Parameter | Specification |
|---|---|
| Drive mechanism | Differential drive |
| Robot length | 0.40 m |
| Robot width | 0.30 m |
| Robot height | 0.15 m |
| Wheel radius | 0.05 m |
| Wheel separation | 0.34 m |
| LiDAR field of view | 360 degrees |
| LiDAR frequency | 10 Hz |
| LiDAR maximum range | 8 m |
| Map resolution | 0.05 m/cell |
| Maximum configured linear velocity | 0.35 m/s |
| Maximum configured angular velocity | 0.80 rad/s |
| Warehouse dimensions | Approximately 10 x 10 m |

## 7. Autonomous Frontier Exploration

The custom exploration algorithm identifies boundaries
between known free space and unexplored regions.

The exploration pipeline includes:

1. Occupancy grid processing
2. Reachable free-space identification
3. Frontier detection
4. Frontier clustering
5. Candidate target generation
6. Obstacle clearance evaluation
7. Candidate ranking
8. Navigation path validation
9. Autonomous goal execution
10. Exploration completion detection
11. Automatic map saving

The optimized implementation evaluates multiple candidate
positions and considers obstacle clearance when selecting
navigation targets.

Progress monitoring, temporary blacklisting and watchdog
recovery mechanisms are used to handle unsuccessful
exploration attempts.

## 8. Custom A* Path Planning

A custom grid-based A* planner was developed independently
of the Nav2 global planner.

Features include:

- Eight-connected grid movement
- Octile-distance heuristic
- Priority queue using Python heapq
- Occupancy grid processing
- Obstacle inflation
- Prevention of diagonal corner cutting
- World-to-grid coordinate conversion
- Grid-to-world coordinate conversion
- TF-based robot position acquisition
- ROS Path message publication
- Planning execution time measurement
- Expanded-node statistics

The generated path can be executed through a separate
custom path follower using the Nav2 FollowPath action.

## 9. Warehouse Task Management

A priority-based warehouse task manager coordinates
simulated pickup and delivery operations.

The task manager implements a finite state machine.

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> MOVING_TO_PICKUP
    MOVING_TO_PICKUP --> LOADING
    LOADING --> MOVING_TO_DELIVERY
    MOVING_TO_DELIVERY --> UNLOADING
    UNLOADING --> IDLE: More tasks
    UNLOADING --> RETURN_HOME: All tasks completed
    RETURN_HOME --> COMPLETED
    COMPLETED --> [*]
```

Additional mechanisms handle navigation failures,
timeouts, cancellation and retry attempts.

Loading and unloading operations are simulated using
timed states rather than physical manipulation hardware.

## 10. Performance Evaluation

### Frontier Exploration Optimization

| Metric | Baseline | Optimized Run 1 | Optimized Run 2 |
|---|---:|---:|---:|
| Exploration time | 296 s | 160 s | 140 s |
| Successful goals | 5 | 16 | 12 |
| Failed target attempts | 6 | 0 | 0 |
| Watchdog recoveries | 6 | 0 | 0 |
| Initial frontier cells | 309 | 309 | 309 |
| Remaining frontier cells | 7 | 0 | 0 |
| Frontier reduction | 97.73% | 100% | 100% |

### Optimization Results

- Average optimized exploration time: 150 seconds
- Exploration time reduction: 49.32%
- Successful optimized exploration goals: 28/28
- Failed optimized target attempts: 0
- Optimized watchdog recoveries: 0

These results are based on one selected baseline run
and two optimized simulation runs.

Frontier reduction is an exploration completion metric,
not a direct measurement of total map accuracy.

### Robot Performance

| Metric | Recorded Result |
|---|---:|
| Total distance travelled | 22.058 m |
| Average velocity | 0.146 m/s |
| Maximum velocity | 0.350 m/s |
| Moving time | 100.38 s |
| Stationary time | 50.46 s |
| Monitoring duration | 150.84 s |

### Custom A* Planner

| Metric | Recorded Result |
|---|---:|
| Map resolution | 0.05 m |
| Generated path length | 5.908 m |
| Path cells | 103 |
| Expanded nodes | 1934 |
| Planning execution time | 18.072 ms |

These measurements represent an individual planning
experiment rather than a comprehensive benchmark.

### Warehouse Mission

| Metric | Recorded Result |
|---|---:|
| Assigned tasks | 3 |
| Completed tasks | 3 |
| Failed tasks | 0 |
| Successful navigation goals | 7 |
| Failed navigation goals | 0 |
| Navigation retries | 0 |
| Task completion rate | 100% |
| Mission duration | 234.06 s |
| Return to home | Successful |

### Waypoint Navigation

| Metric | Recorded Result |
|---|---:|
| Assigned waypoints | 6 |
| Successful waypoints | 6 |
| Failed waypoints | 0 |
| Success rate | 100% |

Experimental logs are available in `experiments/logs/`.

## 11. Repository Structure

```text
autonomous-warehouse-amr/
├── README.md
├── LICENSE
├── .gitignore
├── src/
│   ├── amr_description/
│   │   ├── config/
│   │   ├── launch/
│   │   ├── maps/
│   │   ├── urdf/
│   │   └── worlds/
│   └── amr_control/
│       ├── amr_control/
│       ├── resource/
│       └── test/
├── docs/
└── experiments/
    ├── baseline/
    └── logs/
```

## 12. Installation

### Prerequisites

- Ubuntu 24.04
- ROS 2 Jazzy
- Gazebo Harmonic
- Python 3
- colcon
- rosdep

### Clone the Repository

```bash
git clone <repository-url>
cd autonomous-warehouse-amr
```

### Install Dependencies

```bash
source /opt/ros/jazzy/setup.bash

rosdep update

rosdep install --from-paths src --ignore-src \
--rosdistro jazzy -r -y
```

### Build the Workspace

```bash
colcon build --symlink-install

source install/setup.bash
```

## 13. Running the Project

### Mode 1: Autonomous Warehouse Exploration

Terminal 1:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 launch amr_description autonomous_exploration.launch.py
```

Terminal 2:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 run amr_control frontier_explorer \
--ros-args -p use_sim_time:=true
```

The generated map is saved by default in:

```text
~/amr_maps/
```

### Mode 2: Saved-Map Navigation

Terminal 1:

```bash
ros2 launch amr_description warehouse_navigation.launch.py
```

This launches the warehouse simulation, saved map,
AMCL localization, Nav2 and RViz2.

Navigation goals can be assigned using RViz2 or the
NavigateToPose action.

### Mode 3: Waypoint Navigation

With saved-map navigation running:

```bash
ros2 run amr_control waypoint_navigator \
--ros-args -p use_sim_time:=true
```

### Mode 4: Warehouse Task Management

With saved-map navigation running:

```bash
ros2 run amr_control warehouse_task_manager \
--ros-args -p use_sim_time:=true
```

### Mode 5: Custom A* Path Planning

With saved-map navigation running:

```bash
ros2 run amr_control custom_astar_planner \
--ros-args -p use_sim_time:=true
```

Use the Publish Point tool in RViz2 to select a target.

### Mode 6: Custom Path Execution

Start the custom planner and custom path follower:

```bash
ros2 run amr_control custom_astar_planner \
--ros-args -p use_sim_time:=true &

PLANNER_PID=$!

ros2 run amr_control custom_path_follower \
--ros-args -p use_sim_time:=true
```

Select a new target using Publish Point in RViz2.

After stopping the follower, stop the background planner:

```bash
kill -INT "$PLANNER_PID"
```

Do not run multiple independent navigation goal
generators simultaneously.

### Performance Monitoring

```bash
ros2 run amr_control performance_monitor \
--ros-args -p use_sim_time:=true
```

## 14. Important ROS 2 Interfaces

| Interface | Purpose |
|---|---|
| /scan | LiDAR measurements |
| /odom | Robot odometry |
| /tf | Dynamic transformations |
| /tf_static | Static transformations |
| /clock | Simulation time |
| /map | Occupancy grid map |
| /cmd_vel | Robot velocity commands |
| /clicked_point | Custom planner target |
| /custom_path | Custom A* path |
| /amcl_pose | Estimated robot pose |
| /navigate_to_pose | Navigation action |
| /follow_path | Path execution action |

## 15. Coordinate Transformation Architecture

```text
map
 └── my_amr/odom
      └── my_amr/base_link
           ├── base_link
           └── my_amr/base_link/lidar_sensor
```

The robot_state_publisher provides the remaining
robot model transformations.

## 16. Troubleshooting

### Gazebo Multicast Communication Error

If Gazebo reports:

```text
Exception sending a multicast message:
Network is unreachable
```

Stop the simulation and set the following environment
variable in both terminals before restarting:

```bash
export GZ_IP=127.0.0.1
```

This workaround restored Gazebo communication during
local single-computer testing.

### ROS 2 Nodes Not Discoverable

```bash
ros2 daemon stop
ros2 daemon start
ros2 node list
```

### Verify Sensor Communication

```bash
ros2 topic hz /scan
ros2 topic hz /odom
```

### Verify TF Connectivity

```bash
ros2 run tf2_ros tf2_echo map my_amr/base_link
```

### Verify Navigation Lifecycle

```bash
ros2 lifecycle get /map_server
ros2 lifecycle get /amcl
ros2 lifecycle get /bt_navigator
```

Expected lifecycle state:

```text
active [3]
```

## 17. Current Limitations

- The system has been validated in simulation only.
- Warehouse loading and unloading are simulated.
- Performance experiments use a limited number of runs.
- Custom path execution does not implement continuous
  global replanning.
- Multi-robot coordination is not implemented.
- Independent installation on another computer has not
  yet been validated.
- The corrected waypoint timing implementation requires
  additional runtime verification.

## 18. Future Improvements

- Physical AMR deployment
- Dynamic obstacle-aware global replanning
- Multi-robot fleet management
- Automatic docking and charging
- Warehouse inventory integration
- Computer vision-based object detection
- Advanced task scheduling
- Automated integration and regression testing

## 19. Author

**Sarthak Patil**

Mechanical Engineering | Mechatronics | Robotics

Interests:

- Robotics Software Engineering
- Autonomous Mobile Robots
- ROS 2
- Robot Navigation and Control
- Industrial Automation

## 20. License

This project is licensed under the Apache License 2.0.

See the LICENSE file for details.