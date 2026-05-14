#pragma once

#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <quadrotor_msgs/PositionCommand.h>
#include <Eigen/Dense>
#include <mutex>
#include "uav_path_planner/planner_types.h"

namespace octomap {
class OcTree;
}

namespace uav_path_planner {

struct LocalPlannerOutput {
  quadrotor_msgs::PositionCommand cmd;
  int current_waypoint_index = 0;
  bool goal_reached = false;
};

class LocalPlanner {
 public:
  LocalPlanner() = default;

  void init(const LocalPlannerParams& params, const FrameParams& frames,
            const octomap::OcTree* collision_tree = nullptr,
            std::mutex* tree_mutex = nullptr);

  LocalPlannerOutput computeSetpoint(const nav_msgs::Odometry& odom,
                                     const nav_msgs::Path& path);

  void reset();

  inline int getCurrentWaypointIndex() const { return current_wp_index_; }

 private:
  Eigen::Vector3d interpolateWaypoint(const nav_msgs::Path& path,
                                      double t) const;
  double computeYaw(const Eigen::Vector3d& velocity) const;
  void saturateVelocity(Eigen::Vector3d& vel) const;
  bool checkGoalReached(const Eigen::Vector3d& current_pos,
                        const Eigen::Vector3d& goal_pos) const;
  bool checkPathFree(const Eigen::Vector3d& from,
                     const Eigen::Vector3d& to) const;

  LocalPlannerParams params_;
  FrameParams frames_;
  int current_wp_index_ = 0;
  Eigen::Vector3d last_velocity_ = Eigen::Vector3d::Zero();
  ros::Time last_update_time_;
  const octomap::OcTree* collision_tree_ = nullptr;
  std::mutex* tree_mutex_ = nullptr;
};

}  // namespace uav_path_planner
