# ROS 2 Particle Filter Foundations for TurtleBot3 Localization

A robotics simulation project built with ROS 2 Jazzy that prepares the core building blocks of particle-filter localization for a TurtleBot3 robot. The package launches a Gazebo house-world simulation, generates map-derived distance and likelihood fields, and includes debug nodes for validating motion and sensor models.

Originally developed for COMPSCI 603, this repository is presented here as an engineering portfolio project that demonstrates robotics software development, probabilistic modeling, and reproducible experimentation.

## Project Snapshot

- Built a ROS 2 package that launches TurtleBot3 simulation, ROS-Gazebo topic bridges, RViz visualization, and optional debugging workflows.
- Generated occupancy-map, Euclidean distance-field, and likelihood-field artifacts from a saved SLAM map.
- Implemented reusable Python utilities for map loading, coordinate transforms, field generation, and scan scoring.
- Added motion-model and sensor-model debug nodes to inspect probabilistic behavior before integrating a full localization loop.
- Organized the project with launch files, YAML parameters, scripts, maps, and documented reproduction steps.

## Visual Results

| Metric Map | Distance Field | Likelihood Field |
| --- | --- | --- |
| ![](doc/results/metric_map.png) | ![](doc/results/distance_field.png) | ![](doc/results/likelihood_field.png) |

## Tech Stack

- ROS 2 Jazzy
- TurtleBot3 + Gazebo Sim
- RViz2
- Python, NumPy, SciPy, Pillow, Matplotlib
- YAML configuration and ROS 2 launch files

## Engineering Highlights

### 1. Simulation orchestration

`launch/particle_filter.launch.py` brings up the TurtleBot3 house world, ROS-Gazebo bridges for `/scan`, `/cmd_vel`, and `/clock`, an RViz session, and optional debug nodes for inspecting model behavior in simulation.

### 2. Map-processing pipeline

`scripts/generate_likelihood_field.py` reads a saved ROS occupancy map and produces:

- `metric_map.png`
- `distance_field.png`
- `likelihood_field.png`
- NumPy arrays for the distance and likelihood fields

This pipeline converts a SLAM-generated map into data structures that are commonly used in particle-filter sensor models.

### 3. Motion model debugging

`scripts/motion_model_debug.py` subscribes to odometry, computes motion deltas, samples noisy robot motion using tunable alpha parameters, and publishes pose clouds for inspection in RViz.

### 4. Sensor model debugging

`scripts/sensor_model_debug.py` scores incoming laser scans against a precomputed distance field, publishes a live score, and visualizes beam hit endpoints in the map frame.

### 5. Reusable robotics utilities

`scripts/pf_utils.py` centralizes map parsing, occupancy interpretation, distance transforms, likelihood computation, quaternion helpers, and world-to-map conversion logic.

## Repository Layout

- `launch/particle_filter.launch.py`: main simulation and visualization entry point
- `config/pf_params.yaml`: tunable parameters for motion and sensor model experiments
- `scripts/generate_likelihood_field.py`: offline artifact generation from a saved map
- `scripts/motion_model_debug.py`: motion model sampling and visualization
- `scripts/sensor_model_debug.py`: sensor model scoring and hit visualization
- `scripts/pf_utils.py`: shared math and map-processing utilities
- `maps/house_map.yaml` and `maps/house_map.pgm`: saved environment map
- `doc/results/`: generated output images and NumPy artifacts

## What This Project Demonstrates

- Robotics software integration in a ROS 2 ecosystem
- Probabilistic robotics foundations for localization
- Simulation-based development and debugging
- Data processing with scientific Python libraries
- Clear separation of launch, config, scripts, and generated artifacts

## Current Scope

This repository focuses on the foundational components of particle-filter localization: map preparation, motion-model sampling, and sensor-model scoring. A full closed-loop Monte Carlo Localization node with weighting, resampling, and global pose estimation would be the next natural extension.

## Quick Start

Install the core simulation dependencies:

```bash
sudo apt-get update
sudo apt-get install -y \
  ros-jazzy-turtlebot3-simulations \
  ros-jazzy-turtlebot3-navigation2 \
  ros-jazzy-turtlebot3-cartographer \
  ros-jazzy-turtlebot3-teleop
```

Build inside your ROS 2 workspace:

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

## Reproducing the Mapping and Field Generation Workflow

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

### 5. Generate the final field artifacts

```bash
cd ~/ros2_ws_assignment3
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run particle-filter-ros2 generate_likelihood_field.py \
  --map-yaml ~/ros2_ws_assignment3/src/particle-filter-ros2/maps/house_map.yaml \
  --output-dir ~/ros2_ws_assignment3/src/particle-filter-ros2/doc/results
```

## Included Outputs

The repository already includes generated results for quick review:

- `maps/house_map.yaml`
- `maps/house_map.pgm`
- `doc/results/metric_map.png`
- `doc/results/distance_field.png`
- `doc/results/likelihood_field.png`
- `doc/results/distance_field.npy`
- `doc/results/likelihood_field.npy`
