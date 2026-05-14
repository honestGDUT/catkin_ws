#pragma once

#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <geometry_msgs/PoseStamped.h>
#include <quadrotor_msgs/PositionCommand.h>
#include <mavros_msgs/State.h>
#include <std_msgs/String.h>
#include <Eigen/Dense>
#include <memory>
#include "uav_path_planner/planner_types.h"
#include "uav_path_planner/global_planner.h"
#include "uav_path_planner/local_planner.h"
#include "uav_path_planner/pointcloud_mapper.h"

namespace uav_path_planner {

class PlannerNode {
 public:
  PlannerNode();
  ~PlannerNode() = default;

  bool init();
  void stop();

 private:
  void odomCallback(const nav_msgs::Odometry::ConstPtr& msg);
  void goalCallback(const geometry_msgs::PoseStamped::ConstPtr& msg);
  void mavrosStateCallback(const mavros_msgs::State::ConstPtr& msg);
  void timerCallback(const ros::TimerEvent& event);

  void transitionState(PlannerState new_state);
  void publishHoverCommand();
  bool checkSafety(const Eigen::Vector3d& pos) const;

  // ROS
  ros::NodeHandle nh_;
  ros::Subscriber odom_sub_;
  ros::Subscriber goal_sub_;
  ros::Subscriber mavros_state_sub_;
  ros::Publisher cmd_pub_;
  ros::Publisher path_pub_;
  ros::Publisher status_pub_;
  ros::Timer exec_timer_;

  // State
  PlannerParams params_;
  PlannerState state_ = PlannerState::IDLE;
  nav_msgs::Odometry current_odom_;
  nav_msgs::Path global_path_;
  bool odom_received_ = false;
  bool mavros_connected_ = false;

  // Planners
  GlobalPlanner global_planner_;
  LocalPlanner local_planner_;
  PointCloudMapper mapper_;
};

}  // namespace uav_path_planner
