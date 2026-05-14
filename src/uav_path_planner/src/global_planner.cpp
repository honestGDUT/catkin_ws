#include "uav_path_planner/global_planner.h"
#include <ompl/base/State.h>
#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <ompl/geometric/planners/rrt/RRTstar.h>
#include <ompl/geometric/planners/rrt/RRT.h>
#include <ompl/geometric/planners/prm/PRM.h>
#include <ompl/geometric/planners/est/EST.h>
#include <ompl/geometric/PathSimplifier.h>
#include <geometry_msgs/PoseStamped.h>
#include <octomap/OcTree.h>
#include <mutex>

namespace uav_path_planner {

void GlobalPlanner::init(const GlobalPlannerParams& params,
                          const octomap::OcTree* collision_tree,
                          std::mutex* tree_mutex) {
  params_ = params;
  collision_tree_ = collision_tree;
  tree_mutex_ = tree_mutex;
  setupStateSpace();
  configurePlanner();
  initialized_ = true;
  ROS_INFO("[GlobalPlanner] Initialized with %s planner, bounds [%.1f,%.1f]x[%.1f,%.1f]x[%.1f,%.1f], drone_radius=%.2f",
           params_.planner_type.c_str(),
           params_.map_x_min, params_.map_x_max,
           params_.map_y_min, params_.map_y_max,
           params_.map_z_min, params_.map_z_max,
           params_.drone_radius);
}

void GlobalPlanner::setupStateSpace() {
  auto space = std::make_shared<ompl::base::RealVectorStateSpace>(3);

  ompl::base::RealVectorBounds bounds(3);
  bounds.setLow(0,  params_.map_x_min);
  bounds.setHigh(0, params_.map_x_max);
  bounds.setLow(1,  params_.map_y_min);
  bounds.setHigh(1, params_.map_y_max);
  bounds.setLow(2,  params_.map_z_min);
  bounds.setHigh(2, params_.map_z_max);
  space->setBounds(bounds);

  state_space_ = space;
}

void GlobalPlanner::configurePlanner() {
  simple_setup_ = std::make_shared<ompl::geometric::SimpleSetup>(state_space_);

  ompl::base::PlannerPtr planner;
  if (params_.planner_type == "rrt") {
    planner = std::make_shared<ompl::geometric::RRT>(simple_setup_->getSpaceInformation());
  } else if (params_.planner_type == "prm") {
    planner = std::make_shared<ompl::geometric::PRM>(simple_setup_->getSpaceInformation());
  } else if (params_.planner_type == "est") {
    planner = std::make_shared<ompl::geometric::EST>(simple_setup_->getSpaceInformation());
  } else {
    planner = std::make_shared<ompl::geometric::RRTstar>(simple_setup_->getSpaceInformation());
  }

  simple_setup_->setPlanner(planner);
  simple_setup_->getSpaceInformation()->setStateValidityCheckingResolution(
      params_.collision_check_resolution);

  // OctoMap-based collision check
  double r = params_.drone_radius;
  const octomap::OcTree* tree = collision_tree_;
  std::mutex* mtx = tree_mutex_;

  simple_setup_->setStateValidityChecker(
      [tree, mtx, r](const ompl::base::State* state) {
        if (!tree) return true;
        const auto* s = state->as<ompl::base::RealVectorStateSpace::StateType>();
        double x = s->values[0], y = s->values[1], z = s->values[2];
        octomap::OcTreeKey key;
        if (!tree->coordToKeyChecked(static_cast<float>(x),
                                     static_cast<float>(y),
                                     static_cast<float>(z), key))
          return false;
        if (mtx) mtx->lock();
        octomap::OcTreeNode* node = tree->search(key);
        bool occupied = (node != nullptr && tree->isNodeOccupied(node));
        if (mtx) mtx->unlock();
        return !occupied;
      });
}

bool GlobalPlanner::plan(const Eigen::Vector3d& start,
                         const Eigen::Vector3d& goal,
                         nav_msgs::Path& path_out) {
  return planToYaw(start, goal, 0.0, path_out);
}

bool GlobalPlanner::planToYaw(const Eigen::Vector3d& start,
                              const Eigen::Vector3d& goal,
                              double goal_yaw,
                              nav_msgs::Path& path_out) {
  if (!initialized_) {
    ROS_ERROR("[GlobalPlanner] Not initialized");
    return false;
  }

  ros::Time t_start = ros::Time::now();

  ompl::base::ScopedState<> start_state(state_space_);
  start_state->as<ompl::base::RealVectorStateSpace::StateType>()->values[0] = start.x();
  start_state->as<ompl::base::RealVectorStateSpace::StateType>()->values[1] = start.y();
  start_state->as<ompl::base::RealVectorStateSpace::StateType>()->values[2] = start.z();

  ompl::base::ScopedState<> goal_state(state_space_);
  goal_state->as<ompl::base::RealVectorStateSpace::StateType>()->values[0] = goal.x();
  goal_state->as<ompl::base::RealVectorStateSpace::StateType>()->values[1] = goal.y();
  goal_state->as<ompl::base::RealVectorStateSpace::StateType>()->values[2] = goal.z();

  simple_setup_->setStartAndGoalStates(start_state, goal_state);

  ompl::base::PlannerStatus status = simple_setup_->solve(params_.max_planning_time);

  if (status != ompl::base::PlannerStatus::EXACT_SOLUTION) {
    ROS_WARN("[GlobalPlanner] Planning failed: %s (start: %.2f,%.2f,%.2f  goal: %.2f,%.2f,%.2f)",
             status.asString().c_str(),
             start.x(), start.y(), start.z(),
             goal.x(), goal.y(), goal.z());
    return false;
  }

  if (!simple_setup_->haveSolutionPath()) {
    ROS_ERROR("[GlobalPlanner] No solution path available");
    return false;
  }

  if (params_.simplify_path) {
    simple_setup_->simplifySolution();
  }

  ompl::geometric::PathGeometric ompl_path = simple_setup_->getSolutionPath();
  bool ok = omplPathToROSPath(ompl_path, path_out);

  double elapsed = (ros::Time::now() - t_start).toSec();
  ROS_INFO("[GlobalPlanner] Plan found: %lu waypoints in %.3fs",
           path_out.poses.size(), elapsed);

  return ok;
}

bool GlobalPlanner::omplPathToROSPath(const ompl::geometric::PathGeometric& ompl_path,
                                      nav_msgs::Path& ros_path) {
  ros_path.poses.clear();

  for (size_t i = 0; i < ompl_path.getStateCount(); ++i) {
    const auto* state = ompl_path.getState(i)
        ->as<ompl::base::RealVectorStateSpace::StateType>();

    geometry_msgs::PoseStamped pose;
    pose.header.frame_id = "map";
    pose.header.seq = static_cast<uint32_t>(i);
    pose.pose.position.x = state->values[0];
    pose.pose.position.y = state->values[1];
    pose.pose.position.z = state->values[2];
    pose.pose.orientation.w = 1.0;

    ros_path.poses.push_back(pose);
  }

  ros_path.header.frame_id = "map";
  ros_path.header.stamp = ros::Time::now();

  return !ros_path.poses.empty();
}

}  // namespace uav_path_planner
