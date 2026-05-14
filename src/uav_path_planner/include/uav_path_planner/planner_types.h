#pragma once

#include <string>
#include <ros/ros.h>
#include <Eigen/Dense>

namespace uav_path_planner {

enum class PlannerState {
  IDLE,
  WAITING_FOR_ODOM,
  PLANNING,
  EXECUTING,
  GOAL_REACHED,
  ABORTED
};

inline const char* stateToString(PlannerState s) {
  switch (s) {
    case PlannerState::IDLE:             return "IDLE";
    case PlannerState::WAITING_FOR_ODOM: return "WAITING_FOR_ODOM";
    case PlannerState::PLANNING:         return "PLANNING";
    case PlannerState::EXECUTING:        return "EXECUTING";
    case PlannerState::GOAL_REACHED:     return "GOAL_REACHED";
    case PlannerState::ABORTED:          return "ABORTED";
    default:                             return "UNKNOWN";
  }
}

struct GlobalPlannerParams {
  std::string planner_type = "rrtstar";
  double max_planning_time = 2.0;
  double range = 5.0;
  double goal_bias = 0.05;
  double collision_check_resolution = 0.1;
  bool simplify_path = true;
  double map_x_min = -50.0, map_x_max = 50.0;
  double map_y_min = -50.0, map_y_max = 50.0;
  double map_z_min = 0.0, map_z_max = 30.0;
  double drone_radius = 0.3;

  void loadFromROS(const ros::NodeHandle& nh) {
    nh.param("global_planner/planner_type", planner_type, planner_type);
    nh.param("global_planner/max_planning_time", max_planning_time, max_planning_time);
    nh.param("global_planner/range", range, range);
    nh.param("global_planner/goal_bias", goal_bias, goal_bias);
    nh.param("global_planner/collision_check_resolution", collision_check_resolution, collision_check_resolution);
    nh.param("global_planner/simplify_path", simplify_path, simplify_path);
    nh.param("global_planner/map_x_min", map_x_min, map_x_min);
    nh.param("global_planner/map_x_max", map_x_max, map_x_max);
    nh.param("global_planner/map_y_min", map_y_min, map_y_min);
    nh.param("global_planner/map_y_max", map_y_max, map_y_max);
    nh.param("global_planner/map_z_min", map_z_min, map_z_min);
    nh.param("global_planner/map_z_max", map_z_max, map_z_max);
    nh.param("global_planner/drone_radius", drone_radius, drone_radius);
  }
};

struct LocalPlannerParams {
  double publish_rate = 50.0;
  double lookahead_distance = 2.0;
  double max_velocity = 2.0;
  double max_acceleration = 2.0;
  double max_jerk = 5.0;
  std::string yaw_mode = "face_forward";
  double goal_tolerance = 0.3;
  bool enable_collision_check = true;
  double safety_distance = 0.5;

  void loadFromROS(const ros::NodeHandle& nh) {
    nh.param("local_planner/publish_rate", publish_rate, publish_rate);
    nh.param("local_planner/lookahead_distance", lookahead_distance, lookahead_distance);
    nh.param("local_planner/max_velocity", max_velocity, max_velocity);
    nh.param("local_planner/max_acceleration", max_acceleration, max_acceleration);
    nh.param("local_planner/max_jerk", max_jerk, max_jerk);
    nh.param("local_planner/yaw_mode", yaw_mode, yaw_mode);
    nh.param("local_planner/goal_tolerance", goal_tolerance, goal_tolerance);
    nh.param("local_planner/enable_collision_check", enable_collision_check, enable_collision_check);
    nh.param("local_planner/safety_distance", safety_distance, safety_distance);
  }
};

struct SafetyParams {
  double max_altitude = 50.0;
  double min_altitude = 0.5;
  double geofence_radius = 100.0;

  void loadFromROS(const ros::NodeHandle& nh) {
    nh.param("safety/max_altitude", max_altitude, max_altitude);
    nh.param("safety/min_altitude", min_altitude, min_altitude);
    nh.param("safety/geofence_radius", geofence_radius, geofence_radius);
  }
};

struct FrameParams {
  std::string world_frame = "map";
  std::string body_frame = "base_link";

  void loadFromROS(const ros::NodeHandle& nh) {
    nh.param("frame_id/world_frame", world_frame, world_frame);
    nh.param("frame_id/body_frame", body_frame, body_frame);
  }
};

struct IntegrationParams {
  std::string cmd_topic = "/traj_server/position_command";
  std::string odom_topic = "/iris_0/mavros/local_position/odom";
  std::string goal_topic = "/uav_path_planner/goal";
  std::string mavros_state_topic = "/mavros/state";
  std::string pointcloud_topic = "/iris_0/camera/depth/color/points";
  std::string octomap_topic = "/uav_path_planner/octomap";

  void loadFromROS(const ros::NodeHandle& nh) {
    nh.param("integration/cmd_topic", cmd_topic, cmd_topic);
    nh.param("integration/odom_topic", odom_topic, odom_topic);
    nh.param("integration/goal_topic", goal_topic, goal_topic);
    nh.param("integration/mavros_state_topic", mavros_state_topic, mavros_state_topic);
    nh.param("integration/pointcloud_topic", pointcloud_topic, pointcloud_topic);
    nh.param("integration/octomap_topic", octomap_topic, octomap_topic);
  }
};

struct MapParams {
  double tree_resolution = 0.2;
  double occupancy_threshold = 0.5;
  double publish_rate = 2.0;
  double drone_radius = 0.3;

  void loadFromROS(const ros::NodeHandle& nh) {
    nh.param("map/tree_resolution", tree_resolution, tree_resolution);
    nh.param("map/occupancy_threshold", occupancy_threshold, occupancy_threshold);
    nh.param("map/publish_rate", publish_rate, publish_rate);
    nh.param("map/drone_radius", drone_radius, drone_radius);
  }
};

struct PlannerParams {
  GlobalPlannerParams global_planner;
  LocalPlannerParams local_planner;
  SafetyParams safety;
  FrameParams frame_id;
  IntegrationParams integration;
  MapParams map;

  void loadFromROS(const ros::NodeHandle& nh) {
    global_planner.loadFromROS(nh);
    local_planner.loadFromROS(nh);
    safety.loadFromROS(nh);
    frame_id.loadFromROS(nh);
    integration.loadFromROS(nh);
    map.loadFromROS(nh);
  }
};

}  // namespace uav_path_planner
