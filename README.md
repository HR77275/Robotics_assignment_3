# Particle Filter Localization for a TurtleBot3 in a Simulated House Environment

A robotics portfolio project centered on Monte Carlo localization in ROS 2 Jazzy. The broader project work used wheel odometry and 2D LiDAR from a TurtleBot3 Burger in Gazebo to estimate robot pose inside a known occupancy-grid map using a likelihood-field-based particle filter.

This repository contains the launch/configuration files, map-processing utilities, debug nodes, generated map artifacts, and documentation assets used to build and validate that workflow. The visuals and performance numbers below are drawn from the final project report for this work.

![Converged localization result](doc/img/report_converged.png)

## Project Highlights

- Built a ROS 2 package around TurtleBot3, Gazebo Sim, RViz2, and ROS-Gazebo bridges for simulation-based localization experiments.
- Generated a saved indoor map plus distance-field and likelihood-field artifacts used for LiDAR-based scan scoring.
- Implemented reusable Python utilities for map loading, distance transforms, likelihood computation, coordinate conversion, and scan scoring.
- Added motion-model and sensor-model debug nodes to inspect probabilistic behavior before and during localization experiments.
- Reported localization accuracy below `0.35 m` position error and below `7.2 degrees` yaw error across multiple room initializations in the final evaluation.

## Visual Overview

### Global initialization vs. convergence

| Global particle initialization | Converged localization |
| --- | --- |
| ![](doc/img/report_global_init.png) | ![](doc/img/report_converged.png) |

At startup, particles are spread over valid free-space cells. After scan updates and motion, the particle cloud collapses around the robot's true pose and the LiDAR scan aligns with the map.

### Map artifacts used for localization

| Metric map | Distance field | Likelihood field |
| --- | --- | --- |
| ![](doc/results/metric_map.png) | ![](doc/results/distance_field.png) | ![](doc/results/likelihood_field.png) |

These artifacts are generated from the saved SLAM map and serve as the lookup structures for the likelihood-field sensor model.

### Engineering challenge: distorted maps at indoor-outdoor transitions

![Distorted mapping result](doc/img/report_distorted_map.png)

One of the main lessons from the project was that trying to map both the house interior and the outside region introduced distortion near the transition area. For localization, a smaller but cleaner indoor map produced much more reliable results than a larger distorted map.

## Reported Results

Selected final localization errors from the report are summarized below.

| Trial | Time | Position Error | Yaw Error |
| --- | --- | --- | --- |
| Top-left room | 40 s | 0.16 m | 2.2 deg |
| Bottom-right room | 40 s | 0.34 m | 7.1 deg |
| Right-upper room | 40 s | 0.22 m | 3.4 deg |

Across the tested rooms, the system converged reliably once the robot rotated or moved through a short arc, which helped disambiguate rooms with similar wall geometry.

## Method Summary From the Final Project Report

- Global initialization samples particles over free-space cells with random orientation.
- The motion model decomposes odometry into `delta_rot1`, `delta_trans`, and `delta_rot2`, then injects noise using tunable alpha parameters.
- The sensor model scores projected LiDAR endpoints against a precomputed likelihood field rather than ray tracing every beam.
- Reported experiment settings used `5000` particles, every `8th` LiDAR beam, `sigma_hit = 0.45 m`, and resampling when the effective particle count dropped below `55%` of the total.
- Roughening noise and small random-particle injection were used in the reported experiments to improve recovery and reduce particle impoverishment.

## What Is In This Repository

The checked-in source in this repository currently focuses on the supporting implementation and artifacts behind the project workflow:

- `launch/particle_filter.launch.py`: launches the TurtleBot3 house world, ROS-Gazebo bridges, RViz, and optional debug nodes
- `config/pf_params.yaml`: tunable parameters for motion-model and sensor-model experiments
- `scripts/generate_likelihood_field.py`: generates metric-map, distance-field, and likelihood-field outputs from a saved map
- `scripts/motion_model_debug.py`: samples odometry-driven motion uncertainty and publishes pose clouds for RViz inspection
- `scripts/sensor_model_debug.py`: scores laser scans against a distance field and visualizes beam hit endpoints
- `scripts/pf_utils.py`: shared map-processing, geometry, and sensor-scoring utilities
- `maps/house_map.yaml` and `maps/house_map.pgm`: saved occupancy-grid map used in experiments
- `doc/results/`: generated visualization artifacts and NumPy arrays

## Tech Stack

- ROS 2 Jazzy
- TurtleBot3 Burger
- Gazebo Sim
- RViz2
- Python
- NumPy, SciPy, Pillow, Matplotlib
- YAML configuration and ROS 2 launch files

## Quick Start

Install the simulation dependencies:

```bash
sudo apt-get update
sudo apt-get install -y \
  ros-jazzy-turtlebot3-simulations \
  ros-jazzy-turtlebot3-navigation2 \
  ros-jazzy-turtlebot3-cartographer \
  ros-jazzy-turtlebot3-teleop
```

Build the package inside your ROS 2 workspace:

```bash
cd ~/ros2_ws_assignment3
source /opt/ros/jazzy/setup.bash
colcon build --packages-select particle-filter-ros2
source install/setup.bash
export TURTLEBOT3_MODEL=burger
```

Launch the simulation and RViz:

```bash
ros2 launch particle-filter-ros2 particle_filter.launch.py
```

Enable optional debug nodes when needed:

```bash
ros2 launch particle-filter-ros2 particle_filter.launch.py debug_motion_model:=true
ros2 launch particle-filter-ros2 particle_filter.launch.py debug_sensor_model:=true
```

## Reproducing the Map and Field Generation Workflow

### 1. Start the simulation

```bash
cd ~/ros2_ws_assignment3
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export TURTLEBOT3_MODEL=burger
ros2 launch particle-filter-ros2 particle_filter.launch.py
```

### 2. Run SLAM in a second terminal

```bash
cd ~/ros2_ws_assignment3
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_cartographer cartographer.launch.py use_sim_time:=True
```

### 3. Teleoperate the robot to build a map

```bash
cd ~/ros2_ws_assignment3
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export TURTLEBOT3_MODEL=burger
ros2 run turtlebot3_teleop teleop_keyboard
```

### 4. Save the generated map

```bash
cd ~/ros2_ws_assignment3
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run nav2_map_server map_saver_cli -f ~/ros2_ws_assignment3/src/particle-filter-ros2/maps/house_map
```

### 5. Generate the final artifacts

```bash
cd ~/ros2_ws_assignment3
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run particle-filter-ros2 generate_likelihood_field.py \
  --map-yaml ~/ros2_ws_assignment3/src/particle-filter-ros2/maps/house_map.yaml \
  --output-dir ~/ros2_ws_assignment3/src/particle-filter-ros2/doc/results
```

## Included Outputs

The repository already includes generated outputs for quick review:

- `maps/house_map.yaml`
- `maps/house_map.pgm`
- `doc/results/metric_map.png`
- `doc/results/distance_field.png`
- `doc/results/likelihood_field.png`
- `doc/results/distance_field.npy`
- `doc/results/likelihood_field.npy`
