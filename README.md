# Exploration Planning Task

## Simulation Environment
- #### The simulation is conducted in CARLA version 0.9.15, specifically in Town 5 within the parking area.

- #### Operating System: Ubuntu 22.04

- #### ROS2 Version: Humble

![Parking Area](docs/images/Town5_parking_lot.png)

## Project Structure

The project is structured with navigation libraries implemented as shared libraries, while the ROS 2 application handles integration. The core logic is separated from ROS 2, making the system modular and independent of the middleware.

## Simultaneous Localization and Mapping

The proposed solution involves mapping the environment using a 3D point cloud. The algorithm employs GLIM, which performs direct multi-scan registration by minimizing errors on factor graphs. This approach ensures high accuracy and preserves the consistency of the mapping results.


![Pose Grapgh](docs/images/pose_graph_map.png)


The map is very detailed and accurate even though after many laps the fence points are tracked accuratly as shown in the next image

![Detailed Map](docs/images/map_with_details.png)

And then the map is converted to occupancy grid map by removing the ground and leaving the obstacles.

![OGM](docs/images/ogm.png)

## Online Occupancy Grid Map Generation For Exploration

The algorithm primarily generates a probabilistic occupancy grid map using log-odds representation. It continuously tracks unknown areas and incrementally updates the map as the vehicle moves through the environment.

![Online OGM](docs/videos/online_ogm.gif)

## Frontier-Based Exploration Algorithm

This algorithm is based on the standard frontier-based exploration algorithm, where frontiers are defined as free cells adjacent to unknown regions in a 2D occupancy grid map. The algorithm detects and clusters these frontiers and selects an exploration goal that guides the vehicle toward unexplored areas.

To improve performance and reliability in this specific application, those modifications were introduced:

- Field-of-View (FOV) filtering to consider only frontiers that lies inside a certain FOV

- Distance constraints to avoid selecting targets that are too close or excessively far

- Obstacle clearance enforcement using a metric safety radius around frontiers

- Steering angle limitation to respect vehicle kinematic constraints (selecting frontiers that doesn't require harsh manuvers)

- A frontier is considered valid only if the number of unknown cells surrounding it exceeds a specified threshold.

- Optional bounded search area to restrict exploration to the relevant region of interest

- To prevent hysteresis, the algorithm avoids generating a new goal until the previously assigned goal has been reached or it is occupied with an obstacle.

These extensions make the standard frontier-based approach more suitable for autonomous exploration in structured environments such as parking areas.

![Online Exploration](docs/videos/Exploration.gif)

## Path Planning And Trajectory Following For Parking Manuver

The planning algorithm employs Hybrid A* with Reeds-Shepp curves to generate collision-free, kinematically feasible paths, enabling smooth forward and reverse maneuvers in tight parking scenarios. The resulting path is then assigned a S-curve velocity profile to ensure jerk-free motion.

![Perpendicular Parking ](docs/images/perpendicular_parking.png)

For trajectory following, the lateral controller uses an adaptive pure pursuit algorithm, adjusting the look-ahead distance based on vehicle speed and path curvature, while the longitudinal controller is implemented as a PID controller.

![Perpendicular trajectory ](docs/videos/parking.gif)

## System Behavir Tree

![BT](docs/images/bt.png)

The behavior tree is a reactive priority structure that manages exploration and parking.

Root: A ReactiveFallback node ensures that parking always has higher priority over exploration.

Parking Sequence:

- Checks if a parking slot is detected.

- Checks if the detected slot is valid.

- If valid, cancels any ongoing exploration, plans a path to the parking slot, drives to it, stops the vehicle, and saves the map.

- If invalid, the sequence fails immediately, allowing exploration to continue.

Exploration Sequence:

- Initializes SLAM.

- Continuously explores safely while monitoring for an exploration timeout.

- Stops the vehicle and saves the map if no valid parking slot is found.

- This design ensures the system explores the environment while immediately switching to park when a valid parking slot is detected, and always saves the map at the end of either task.

## How to build 

The solution has two building scripts one for the navigation libraries and one for the ros2 apps

### Building Libraries

To build the required libraries, follow these steps:

1. Navigate to the `libs_build` directory:

```bash
cd scripts/libs_build/
```

2. Run the build script:
```bash
./libs_build.sh
```
This will create the build and install folders and install the shared libraries 


### Building ros2 apps

To build the required apps, follow these steps:

1. Navigate to the `ros2_apps_build` directory:

```bash
 cd scripts/ros2_apps_build/
```

2. Run the build script:
```bash
./colcon_build.sh
```
This will build and install the ros2 apps 

