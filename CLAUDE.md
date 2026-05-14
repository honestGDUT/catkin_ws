# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Build System

This is a **ROS Noetic** catkin workspace using `catkin_tools`. Always source the ROS environment before building or running:

```bash
source /opt/ros/noetic/setup.bash
source /home/hzh/catkin_ws/devel/setup.bash
```

### Build commands

```bash
# Build all packages
catkin build

# Build a single package
catkin build <package_name>

# Build with verbose output (useful for debugging compile errors)
catkin build --verbose

# Clean build
catkin clean <package_name> && catkin build <package_name>
```

The workspace uses `devel_layout: linked` (not merged/isolated), so all build artifacts go to `devel/`. The `build/` directory is the build space.

### Catkin tools config

Config is at `.catkin_tools/profiles/default/config.yaml`. The workspace is `install: false` (no install step, only devel). Blacklist and whitelist are empty — all packages in `src/` are built.

## Architecture Overview

This workspace implements an **autonomous UAV perching system** — trajectory planning and control for drones that land on vertical/inclined surfaces (wall perching). It also contains ground robot simulation packages for indoor service robots.

The system is organized into three functional layers plus supporting packages:

### Perception / State Estimation
- **VINS-Fusion** (`src/VINS-Fusion/`): Visual-inertial odometry (VIO) from HKUST. Provides odometry at 200+ Hz via `vins_estimator`. Supports mono+IMU, stereo+IMU, and stereo-only modes. Requires Ceres Solver. Config files in `config/` subdirs (euroc, xtdrone_sitl, realsense_d435i, etc.).
- **apriltag_ros** / **ar_track_alvar** / **aruco_ros**: AprilTag/AR marker detection for precision landing pad localization.
- **landpad_det** (`src/landpad_det/`): Custom landing pad detector (C++ node, `landpad_det.cpp`).

### Planning
- **Fast-Perching** (`src/Fast-Perching/`): The core planner for aerial perching from ZJU FAST Lab. Uses MINCO trajectory representation. Contains sub-packages:
  - `planning/` — Main perching planner nodelet, subscribes to odom/target, publishes trajectory
  - `traj_opt/` — Trajectory optimization library and `traj_server` node
  - `perception_kcf/` — KCF-based visual tracking for perching target
  - `odom_vis/` — Odometry and FOV visualization tools
  - `vis_utils/` — Trajectory visualization scripts
- **uav_planner** (`src/uav_planner/`): UAV precision landing planner with ArUco detection, landing control, and GPS-based flight scripts. Contains `aruco_detector.cpp`, `landing_control_p200.cpp`, and `gps_fly.py`.
- **nav_pkg** (`src/nav_pkg/`): Navigation package with launch files, maps, and RViz config.

### Control
- **px4ctrl** (`src/px4ctrl/`): Primary PX4 flight controller from ZJU FAST Lab. Interfaces with PX4 autopilot via MAVROS. Three modes: MANUAL_CTRL (L1), AUTO_HOVER (L2), CMD_CTRL (L3). Key source files:
  - `src/px4ctrl_node.cpp` — ROS node entry point, topics/services
  - `src/controller.cpp` — Core control logic (cascaded PID + feedforward)
  - `src/PX4CtrlFSM.cpp` — Finite state machine
  - `src/input.cpp` — Input handling, odometry frame conventions
  - `scripts/` — Utility scripts (joy_to_rcin, odom_to_path, plot_debug, etc.)
- **ctrl** (`src/ctrl/`): Alternative controller (originally `N3Ctrl` for DJI N3, adapted for PX4/MAVROS). Same 3-state FSM as px4ctrl but uses SE3 geometric control with body-rate output (not angle output). See `src/ctrl/CLAUDE.md` for details.

### Simulation & Ground Vehicles
- **catvehicle** (`src/catvehicle/`): Autonomous vehicle simulation in Gazebo with SICK laser, Hector SLAM, and velocity control. Simulink-generated nodes (cmdvel2gazebo, stepvel, obstaclestopper) handle low-level Gazebo interfacing.
- **wpr_simulation** (`src/wpr_simulation/`): Indoor service robot simulation (from 6-robot.com). C++ nodes for keyboard/demo velocity control, Python scripts for CV demos.
- **wpb_home** (`src/wpb_home/`): Full indoor robot stack with bringup, behaviors, tutorials, remote apps, and Python interfaces.

### Utilities
- **utils/**: Collection of small supporting packages:
  - `uav_utils` — Common UAV math/utility functions
  - `quadrotor_msgs` — Custom message types for quadrotor control
  - `pose_utils` — Pose transformation utilities
  - `rviz_plugins` — Custom RViz visualization plugins
  - `DecompROS/` — Convex decomposition for planning
  - `catkin_simple` — Simplified CMake macros for catkin
  - `cmake_utils` — CMake module helpers

### Sensor Drivers
- **sicktoolbox** / **sicktoolbox_wrapper**: SICK LMS2xx LIDAR ROS driver.

## Key Conventions

### Coordinate Frames
- Odometry pose: **front-X, left-Y, up-Z** (ROS convention). Drone heading points +X, thrust direction is +Z.
- Velocity is defined in the **world frame** by default (not body frame). If using body-frame velocity, set `VEL_IN_BODY` to 1 in `px4ctrl/src/input.cpp`.

### Control Flow (PX4 Perching)
1. VINS-Fusion provides odometry at 200+ Hz
2. ArUco/AprilTag detection identifies landing target
3. Fast-Perching planner computes perching trajectory
4. px4ctrl executes trajectory via MAVROS → PX4 offboard mode

### MAVROS Communication
- px4ctrl communicates with PX4 via MAVROS topics: `/mavros/state`, `/mavros/imu/data`, `/mavros/rc/in`, `/mavros/setpoint_raw/attitude`
- Serial connection to PX4 TELEM2 port at 921600 baud
- Hardware flow control recommended (use `serial-hwfc://` URL scheme)

## Fast-Perching Sub-Workspace

The `src/Fast-Perching/` directory is itself a catkin workspace (has its own `build/`, `devel/`, and `src/CMakeLists.txt`). It was likely originally built standalone. When building from the top-level workspace, its packages should be included automatically since the top-level CMakeLists uses `catkin_workspace()`.

To source it independently after building:
```bash
source /home/hzh/catkin_ws/src/Fast-Perching/devel/setup.bash
```

## Scripts

Top-level `scripts/` contains:
- `xtdrone_run_vio.sh` — Launch VINS-Fusion for XTDrone SITL simulation
- `joy_to_rcin.py` — Map joystick input to MAVROS RC input
- `gps_fly.py` — GPS-based drone waypoint controller

## Notes

- The codebase is primarily Chinese-language documented (READMEs, comments in px4ctrl and uav_planner).
- Several packages (cmdvel2gazebo, stepvel, obstaclestopper) are **MATLAB/Simulink codegen** outputs, not hand-written C++.
- The `.vscode/settings.json` configures Python paths for ROS Noetic and sets the CMake source directory to `src/Ctrl` (a stale setting).
