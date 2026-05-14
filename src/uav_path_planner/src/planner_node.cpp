#include "uav_path_planner/planner_node.h"
#include <tf/tf.h>

namespace uav_path_planner {

PlannerNode::PlannerNode() : nh_("~") {}

bool PlannerNode::init() {
  params_.loadFromROS(nh_);

  // Subscribers
  odom_sub_ = nh_.subscribe<nav_msgs::Odometry>(
      params_.integration.odom_topic, 10, &PlannerNode::odomCallback, this);
  goal_sub_ = nh_.subscribe<geometry_msgs::PoseStamped>(
      params_.integration.goal_topic, 1, &PlannerNode::goalCallback, this);
  mavros_state_sub_ = nh_.subscribe<mavros_msgs::State>(
      params_.integration.mavros_state_topic, 1, &PlannerNode::mavrosStateCallback, this);

  // Publishers
  cmd_pub_ = nh_.advertise<quadrotor_msgs::PositionCommand>(
      params_.integration.cmd_topic, 10);
  path_pub_ = nh_.advertise<nav_msgs::Path>("/uav_path_planner/global_path", 1, true);
  status_pub_ = nh_.advertise<std_msgs::String>("/uav_path_planner/status", 1, true);

  // Initialize point cloud mapper (OctoMap)
  mapper_.init(nh_,
               params_.integration.pointcloud_topic,
               params_.integration.octomap_topic,
               params_.frame_id.world_frame,
               params_.map.tree_resolution,
               params_.map.publish_rate);

  // Initialize sub-planners with collision tree
  global_planner_.init(params_.global_planner,
                       mapper_.getTree(),
                       &mapper_.mutex());
  local_planner_.init(params_.local_planner, params_.frame_id,
                      mapper_.getTree(),
                      &mapper_.mutex());

  // Timer for local planner execution
  double period = 1.0 / params_.local_planner.publish_rate;
  exec_timer_ = nh_.createTimer(ros::Duration(period), &PlannerNode::timerCallback, this);

  ROS_INFO("[PlannerNode] Initialized");
  ROS_INFO("  - Odom topic:      %s", params_.integration.odom_topic.c_str());
  ROS_INFO("  - Goal topic:      %s", params_.integration.goal_topic.c_str());
  ROS_INFO("  - Command topic:   %s", params_.integration.cmd_topic.c_str());
  ROS_INFO("  - Cloud topic:     %s", params_.integration.pointcloud_topic.c_str());
  ROS_INFO("  - Octomap topic:   %s", params_.integration.octomap_topic.c_str());
  ROS_INFO("  - Publish rate:    %.0f Hz", params_.local_planner.publish_rate);

  return true;
}

void PlannerNode::stop() {
  exec_timer_.stop();
  publishHoverCommand();
}

void PlannerNode::odomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
  current_odom_ = *msg;
  if (!odom_received_) {
    odom_received_ = true;
    ROS_INFO("[PlannerNode] Odometry received");
    if (state_ == PlannerState::IDLE) {
      transitionState(PlannerState::WAITING_FOR_ODOM);
    }
  }
}

void PlannerNode::goalCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
  if (!odom_received_) {
    ROS_WARN("[PlannerNode] Goal received but no odometry yet, ignoring");
    return;
  }

  Eigen::Vector3d start(current_odom_.pose.pose.position.x,
                         current_odom_.pose.pose.position.y,
                         current_odom_.pose.pose.position.z);
  Eigen::Vector3d goal(msg->pose.position.x,
                        msg->pose.position.y,
                        msg->pose.position.z);

  ROS_INFO("[PlannerNode] Goal received: (%.2f, %.2f, %.2f)", goal.x(), goal.y(), goal.z());

  if (!checkSafety(goal)) {
    ROS_ERROR("[PlannerNode] Goal violates safety constraints, aborting");
    transitionState(PlannerState::ABORTED);
    return;
  }

  transitionState(PlannerState::PLANNING);

  nav_msgs::Path path;
  if (!global_planner_.plan(start, goal, path)) {
    ROS_ERROR("[PlannerNode] Global planning failed");
    transitionState(PlannerState::ABORTED);
    return;
  }

  global_path_ = path;
  path_pub_.publish(global_path_);
  local_planner_.reset();

  ROS_INFO("[PlannerNode] Global path: %lu waypoints", path.poses.size());
  transitionState(PlannerState::EXECUTING);
}

void PlannerNode::mavrosStateCallback(const mavros_msgs::State::ConstPtr& msg) {
  bool was_connected = mavros_connected_;
  mavros_connected_ = msg->connected;
  if (!was_connected && mavros_connected_) {
    ROS_INFO("[PlannerNode] MAVROS connected");
  } else if (was_connected && !mavros_connected_) {
    ROS_WARN("[PlannerNode] MAVROS disconnected");
  }
}

void PlannerNode::timerCallback(const ros::TimerEvent& /*event*/) {
  if (state_ != PlannerState::EXECUTING) {
    if (state_ == PlannerState::WAITING_FOR_ODOM && odom_received_) {
      publishHoverCommand();
    }
    return;
  }

  if (global_path_.poses.empty()) {
    publishHoverCommand();
    return;
  }

  auto output = local_planner_.computeSetpoint(current_odom_, global_path_);

  if (output.goal_reached) {
    ROS_INFO("[PlannerNode] Goal reached!");
    cmd_pub_.publish(output.cmd);
    transitionState(PlannerState::GOAL_REACHED);
    return;
  }

  cmd_pub_.publish(output.cmd);
}

void PlannerNode::transitionState(PlannerState new_state) {
  if (state_ == new_state) return;
  ROS_INFO("[PlannerNode] State: %s -> %s",
           stateToString(state_), stateToString(new_state));
  state_ = new_state;

  std_msgs::String status_msg;
  status_msg.data = stateToString(new_state);
  status_pub_.publish(status_msg);
}

void PlannerNode::publishHoverCommand() {
  if (!odom_received_) return;

  quadrotor_msgs::PositionCommand cmd;
  cmd.header.stamp = ros::Time::now();
  cmd.header.frame_id = params_.frame_id.world_frame;
  cmd.position = current_odom_.pose.pose.position;
  cmd.velocity.x = cmd.velocity.y = cmd.velocity.z = 0;
  cmd.acceleration.x = cmd.acceleration.y = cmd.acceleration.z = 0;
  cmd.jerk.x = cmd.jerk.y = cmd.jerk.z = 0;
  cmd.yaw = tf::getYaw(current_odom_.pose.pose.orientation);
  cmd.yaw_dot = 0;
  cmd.kx[0] = cmd.kx[1] = cmd.kx[2] = 3.5;
  cmd.kv[0] = cmd.kv[1] = cmd.kv[2] = 2.5;
  cmd.trajectory_id = 0;
  cmd.trajectory_flag = quadrotor_msgs::PositionCommand::TRAJECTORY_STATUS_READY;

  cmd_pub_.publish(cmd);
}

bool PlannerNode::checkSafety(const Eigen::Vector3d& pos) const {
  if (pos.z() > params_.safety.max_altitude) {
    ROS_WARN("[PlannerNode] Goal altitude %.2f exceeds max %.2f",
             pos.z(), params_.safety.max_altitude);
    return false;
  }
  if (pos.z() < params_.safety.min_altitude) {
    ROS_WARN("[PlannerNode] Goal altitude %.2f below min %.2f",
             pos.z(), params_.safety.min_altitude);
    return false;
  }
  double dist = std::sqrt(pos.x()*pos.x() + pos.y()*pos.y());
  if (dist > params_.safety.geofence_radius) {
    ROS_WARN("[PlannerNode] Goal distance %.2f exceeds geofence %.2f",
             dist, params_.safety.geofence_radius);
    return false;
  }
  return true;
}

}  // namespace uav_path_planner
