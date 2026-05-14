# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Package Identity

**N3Ctrl** — high-level quadrotor controller originally for DJI N3 flight controller (HKUST Aerial Robotics), adapted for PX4 autopilot via MAVROS. Single executable `Ctrl_node`.

## Build

```bash
# From workspace root, after sourcing ROS Noetic:
source /opt/ros/noetic/setup.bash
source /home/hzh/catkin_ws/devel/setup.bash
catkin build ctrl
```

Dependencies: `quadrotor_msgs`, `uav_utils`, `mavros`, `geometry_msgs`, Eigen 3.3.

## Architecture

Single ROS node (`Ctrl_node`) composed of three core classes:

### Ctrl_node.cpp — Entry Point
Wires all subscribers and the control publisher, then runs the main loop at `ctrl_rate` (typically 100 Hz). Subscribers:
- `/iris_0/mavros/state` → `State_Data_t`
- `/iris_0/mavros/rc/in` → `RC_Data_t`
- `odom` (remapped from `/iris_0/mavros/local_position/odom`) → `Odom_Data_t`
- `imu` (remapped from `/iris_0/mavros/imu/data`) → `Imu_Data_t`
- `cmd` (remapped from e.g. `/traj_server/position_command`) → `Command_Data_t`

Publisher: `/iris_0/mavros/setpoint_raw/attitude` → `mavros_msgs::AttitudeTarget`

Main loop calls `CtrlFSM::process()` each iteration, which runs the FSM, updates the controller output, publishes to PX4, and updates the hover thrust KF.

### CtrlFSM — 3-State Finite State Machine
File: `src/CtrlFSM.h`, `src/CtrlFSM.cpp`

States and transitions:

```
MANUAL_CTRL ──(RC ch4 > 0.75 + odom valid + ch5 low)──→ AUTO_HOVER
AUTO_HOVER  ──(!API mode OR odom lost)─────────────────→ MANUAL_CTRL
AUTO_HOVER  ──(RC ch5 > 0.75 + cmd valid + OFFBOARD)───→ CMD_CTRL
CMD_CTRL    ──(!API mode OR odom lost)─────────────────→ MANUAL_CTRL
CMD_CTRL    ──(!command mode OR cmd lost)──────────────→ AUTO_HOVER
```

RC channel mapping:
- Channel 4 (mode): value > 0.75 = API mode enabled. Rising edge triggers AUTO_HOVER entry.
- Channel 5 (gear): value > 0.75 = command mode. Rising edge in AUTO_HOVER triggers `traj_start_trigger` publish and allows transition to CMD_CTRL.

AUTO_HOVER entry safety checks: odom must be fresh, velocity < 3 m/s, no commands arriving, gear must not already be in command mode. FSM sends 5 setpoints + calls OFFBOARD mode toggle before entering.

On state change: gains are re-configured (`hover_gain` for AUTO_HOVER, `track_gain` for CMD_CTRL).

### Controller — SE3 Geometric Controller
File: `src/controller.h`, `src/controller.cpp`

Active path outputs body rates + normalized thrust (not attitude + thrust). Published as `mavros_msgs::AttitudeTarget` with `IGNORE_ATTITUDE` type mask.

Control pipeline in `Controller::update()`:

1. **Feedforward**: `computeNominalReferenceInputs()` computes reference body rates and orientation from desired acceleration, jerk, yaw, and heading rate using differential flatness.
2. **Feedback**: PID position error (`e_p = des.p - odom.p`), PID velocity error (`e_v = des.v + u_p - odom.v`) with integration, plus yaw error → computes `F_des`.
3. **Saturation**: F_des thrust clamped to [0.5mg, 2mg], tilt angle clamped to 30°.
4. **Attitude loop**: `computeDesiredAttitude(F_des/mass, des.yaw, odom.q)` → `computeFeedBackControlBodyrates(desired_attitude, odom.q)` uses quaternion error * Krp/Kyaw to produce body rate feedback.
5. **Output**: feedforward rates + feedback rates → `u.roll_rate`, `u.pitch_rate`, `u.yaw_rate`, and `u.thrust = F_des · z_body / full_thrust` (clamped to 0.9).

There is a large block of **commented-out legacy code** in `controller.cpp` that used a simpler approach: roll/pitch angle commands instead of body rates, with Z-Y-X vs Z-X-Y rotation sequence selection. The active path is the SE3 body-rate approach.

Gains (diagonal matrices): Kp, Kv, Kvi, Ka for position/velocity/integral/acceleration feedforward; Kyaw for yaw; Krp for attitude error body-rate feedback.

### HovThrKF — Hover Thrust Kalman Filter
File: `src/hovthrkf.h`, `src/hovthrkf.cpp`

Online estimation of the hovering thrust percentage to compensate for battery droop or payload changes.

Two methods available:
- **Full KF** (`process()` + `update()`): 2-state KF (hov_percent, velocity). Uses IMU accelerometer for measurement update.
- **simple_update(des_v, odom_v)**: Simple integrator: `x(0) += (des_v.z - odom_v.z) * 0.001`. This is the **active method** used in `CtrlFSM::process()`.

Hover percent is clamped to `[percent_lower_limit, percent_higher_limit]` (default 0.40–0.77).
When `use_hov_percent_kf` is true, `full_thrust = mass * gra / hov_thr` is recomputed each cycle.

### input.h / input.cpp — Data Aggregation
File: `src/input.h`, `src/input.cpp`

Five data classes that parse and store ROS messages:
- `RC_Data_t`: Channels 4/5 mapped to `mode`/`gear` (normalized 0–1). Detects rising edges for `enter_api_mode` / `enter_command_mode`.
- `Odom_Data_t`: Extracts pose/velocity from `nav_msgs::Odometry`. **Critical**: transforms PX4 body-frame twist to world frame (`v = q * v`) since PX4 `local_position/odom` gives twist in body frame.
- `Imu_Data_t`: Extracts angular velocity, linear acceleration, orientation.
- `State_Data_t`: Holds PX4 state (current flight mode).
- `Command_Data_t`: Parses `quadrotor_msgs::PositionCommand` (position, velocity, acceleration, jerk, yaw, heading_rate).

## Configuration

YAML config loaded via `<rosparam command="load" file="..."/>` in launch files. Example: `config/ctrl_param_fpv.yaml`.

Key parameters:
- `mass`, `gra`, `hov_percent`: Used to compute `full_thrust = mass * gra / hov_percent` on init
- `ctrl_rate`: Control loop frequency (100 Hz typical)
- `gain/hover/*` and `gain/track/*`: Separate PID+feedforward gain sets for each FSM state
- `hover/use_hov_percent_kf`: Enable online hover thrust adaptation
- `hover/percent_lower_limit`, `hover/percent_higher_limit`: Clamp range for KF estimate
- `msg_timeout/*`: Timeout thresholds for each data source (0.5s typical)
- `use_yaw_rate_ctrl`: If true, output yaw rate; if false, output absolute yaw (currently hardcoded to yaw rate in controller)

All parameters are **required** — `read_essential_param` calls `ROS_BREAK()` if any is missing.

## Launch Files

- `ctrl_md.launch`: Standard launch. Remaps odom/cmd/imu to PX4 SITL topic namespaces. Loads `ctrl_param_$(arg uavname).yaml`.
- `px4.launch`, `px4_sitl_outdoor.launch`: Variants for different simulation environments.

## Coordinate Frames

- World frame: ENU (East-North-Up) — consistent with PX4.
- Body frame: FRD (Front-Right-Down) — PX4 convention for body rates.
- PX4 `local_position/odom` velocity is in body frame → transformed to world frame in `Odom_Data_t::feed()`.
- The SE3 controller computes desired thrust direction in world frame, then converts to body rates for PX4.

## Relationship to px4ctrl

Both are quadrotor controllers from ZJU FAST Lab with similar FSM architecture (MANUAL_CTRL/AUTO_HOVER/CMD_CTRL). Key differences:
- ctrl uses SE3 geometric control with **body rates** output (newer approach); px4ctrl uses cascaded PID with **angle** output
- ctrl was originally N3Ctrl (DJI N3 target); px4ctrl was built for PX4 from the start
- px4ctrl has more features (joy_to_rcin, odom_to_path scripts, more config options)
- Both use the same `quadrotor_msgs::PositionCommand` input format from trajectory planners
