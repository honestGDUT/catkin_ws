#pragma once

#include <ros/ros.h>
#include <nav_msgs/Path.h>
#include <Eigen/Dense>
#include <ompl/base/SpaceInformation.h>
#include <ompl/base/StateSpace.h>
#include <ompl/geometric/SimpleSetup.h>
#include "uav_path_planner/planner_types.h"

namespace octomap {
class OcTree;
}

namespace uav_path_planner {

class GlobalPlanner {
 public:
  GlobalPlanner() = default;

  void init(const GlobalPlannerParams& params,
            const octomap::OcTree* collision_tree = nullptr,
            std::mutex* tree_mutex = nullptr);

  bool plan(const Eigen::Vector3d& start,
            const Eigen::Vector3d& goal,
            nav_msgs::Path& path_out);

  bool planToYaw(const Eigen::Vector3d& start,
                 const Eigen::Vector3d& goal,
                 double goal_yaw,
                 nav_msgs::Path& path_out);

 private:
  void setupStateSpace();
  void configurePlanner();
  bool omplPathToROSPath(const ompl::geometric::PathGeometric& ompl_path,
                         nav_msgs::Path& ros_path);

  GlobalPlannerParams params_;
  ompl::base::StateSpacePtr state_space_;
  ompl::geometric::SimpleSetupPtr simple_setup_;
  const octomap::OcTree* collision_tree_ = nullptr;
  std::mutex* tree_mutex_ = nullptr;
  bool initialized_ = false;
};

}  // namespace uav_path_planner
