#include "uav_path_planner/local_planner.h"
#include <cmath>
#include <tf/tf.h>
#include <octomap/OcTree.h>

namespace uav_path_planner {

void LocalPlanner::init(const LocalPlannerParams& params, const FrameParams& frames,
                         const octomap::OcTree* collision_tree,
                         std::mutex* tree_mutex) {
  params_ = params;
  frames_ = frames;
  collision_tree_ = collision_tree;
  tree_mutex_ = tree_mutex;
  reset();
  ROS_INFO("[LocalPlanner] Initialized: max_vel=%.1f m/s, max_acc=%.1f m/s^2, "
           "goal_tol=%.2f m, rate=%.0f Hz, collision=%s",
           params_.max_velocity, params_.max_acceleration,
           params_.goal_tolerance, params_.publish_rate,
           params_.enable_collision_check ? "on" : "off");
}

void LocalPlanner::reset() {
  current_wp_index_ = 0;
  last_velocity_ = Eigen::Vector3d::Zero();
  last_update_time_ = ros::Time();
}

LocalPlannerOutput LocalPlanner::computeSetpoint(const nav_msgs::Odometry& odom,
                                                  const nav_msgs::Path& path) {
  LocalPlannerOutput output;
  output.cmd.header.stamp = ros::Time::now();
  output.cmd.header.frame_id = frames_.world_frame;

  if (path.poses.empty()) {
    output.cmd.position = odom.pose.pose.position;
    output.cmd.velocity.x = output.cmd.velocity.y = output.cmd.velocity.z = 0;
    output.cmd.acceleration.x = output.cmd.acceleration.y = output.cmd.acceleration.z = 0;
    output.cmd.yaw = tf::getYaw(odom.pose.pose.orientation);
    output.goal_reached = false;
    return output;
  }

  const auto& last_pose = path.poses.back().pose.position;
  Eigen::Vector3d goal_pos(last_pose.x, last_pose.y, last_pose.z);
  Eigen::Vector3d current_pos(odom.pose.pose.position.x,
                               odom.pose.pose.position.y,
                               odom.pose.pose.position.z);

  if (checkGoalReached(current_pos, goal_pos)) {
    output.cmd.position = path.poses.back().pose.position;
    output.cmd.velocity.x = output.cmd.velocity.y = output.cmd.velocity.z = 0;
    output.cmd.acceleration.x = output.cmd.acceleration.y = output.cmd.acceleration.z = 0;
    output.cmd.yaw = 0;
    output.goal_reached = true;
    output.current_waypoint_index = static_cast<int>(path.poses.size()) - 1;
    return output;
  }

  // Advance waypoint index based on lookahead
  double accumulated_dist = 0.0;
  for (size_t i = current_wp_index_ + 1; i < path.poses.size(); ++i) {
    const auto& p0 = path.poses[i - 1].pose.position;
    const auto& p1 = path.poses[i].pose.position;
    double dx = p1.x - p0.x, dy = p1.y - p0.y, dz = p1.z - p0.z;
    accumulated_dist += std::sqrt(dx*dx + dy*dy + dz*dz);

    if (accumulated_dist >= params_.lookahead_distance) {
      current_wp_index_ = static_cast<int>(i);
      break;
    }
  }

  // Ensure index is valid
  if (current_wp_index_ >= static_cast<int>(path.poses.size())) {
    current_wp_index_ = static_cast<int>(path.poses.size()) - 1;
  }

  const auto& target_pose = path.poses[current_wp_index_].pose;
  const auto& target_pos = target_pose.position;

  // Compute desired velocity toward target
  Eigen::Vector3d desired_vel(
      target_pos.x - current_pos.x(),
      target_pos.y - current_pos.y(),
      target_pos.z - current_pos.z());

  double dist_to_target = desired_vel.norm();
  if (dist_to_target > 0.01) {
    double speed = std::min(params_.max_velocity, dist_to_target * 2.0);
    desired_vel = desired_vel.normalized() * speed;
  } else {
    desired_vel = Eigen::Vector3d::Zero();
  }

  saturateVelocity(desired_vel);

  // Check for obstacles on the path ahead
  if (params_.enable_collision_check && collision_tree_ &&
      !checkPathFree(current_pos,
                     Eigen::Vector3d(target_pos.x, target_pos.y, target_pos.z))) {
    ROS_WARN_THROTTLE(1.0, "[LocalPlanner] Obstacle ahead, hovering");
    output.cmd.position = odom.pose.pose.position;
    output.cmd.velocity.x = output.cmd.velocity.y = output.cmd.velocity.z = 0;
    output.cmd.acceleration.x = output.cmd.acceleration.y = output.cmd.acceleration.z = 0;
    output.cmd.yaw = tf::getYaw(odom.pose.pose.orientation);
    output.goal_reached = false;
    output.current_waypoint_index = current_wp_index_;
    return output;
  }

  // Compute acceleration from velocity change
  Eigen::Vector3d accel = Eigen::Vector3d::Zero();
  if (!last_update_time_.isZero()) {
    double dt = (ros::Time::now() - last_update_time_).toSec();
    if (dt > 0.001) {
      accel = (desired_vel - last_velocity_) / dt;
      double acc_norm = accel.norm();
      if (acc_norm > params_.max_acceleration) {
        accel = accel / acc_norm * params_.max_acceleration;
      }
    }
  }

  // Fill PositionCommand
  output.cmd.position.x = target_pos.x;
  output.cmd.position.y = target_pos.y;
  output.cmd.position.z = target_pos.z;

  output.cmd.velocity.x = desired_vel.x();
  output.cmd.velocity.y = desired_vel.y();
  output.cmd.velocity.z = desired_vel.z();

  output.cmd.acceleration.x = accel.x();
  output.cmd.acceleration.y = accel.y();
  output.cmd.acceleration.z = accel.z();

  output.cmd.jerk.x = output.cmd.jerk.y = output.cmd.jerk.z = 0;

  double desired_yaw = computeYaw(desired_vel);
  output.cmd.yaw = desired_yaw;
  output.cmd.yaw_dot = 0;

  // Default gains (px4ctrl uses its own internal gains, these are placeholders)
  output.cmd.kx[0] = output.cmd.kx[1] = output.cmd.kx[2] = 3.5;
  output.cmd.kv[0] = output.cmd.kv[1] = output.cmd.kv[2] = 2.5;

  output.cmd.trajectory_id = 0;
  output.cmd.trajectory_flag = quadrotor_msgs::PositionCommand::TRAJECTORY_STATUS_READY;

  output.goal_reached = false;
  output.current_waypoint_index = current_wp_index_;

  last_velocity_ = desired_vel;
  last_update_time_ = ros::Time::now();

  return output;
}

Eigen::Vector3d LocalPlanner::interpolateWaypoint(const nav_msgs::Path& path,
                                                   double t) const {
  if (path.poses.empty()) return Eigen::Vector3d::Zero();
  if (path.poses.size() == 1) {
    const auto& p = path.poses[0].pose.position;
    return Eigen::Vector3d(p.x, p.y, p.z);
  }

  int idx = static_cast<int>(t);
  double frac = t - idx;
  idx = std::max(0, std::min(idx, static_cast<int>(path.poses.size()) - 2));

  const auto& p0 = path.poses[idx].pose.position;
  const auto& p1 = path.poses[idx + 1].pose.position;

  return Eigen::Vector3d(
      p0.x + frac * (p1.x - p0.x),
      p0.y + frac * (p1.y - p0.y),
      p0.z + frac * (p1.z - p0.z));
}

double LocalPlanner::computeYaw(const Eigen::Vector3d& velocity) const {
  if (params_.yaw_mode == "fixed") return 0.0;
  if (velocity.norm() < 0.1) return last_velocity_.norm() > 0.1
      ? std::atan2(last_velocity_.y(), last_velocity_.x()) : 0.0;
  return std::atan2(velocity.y(), velocity.x());
}

void LocalPlanner::saturateVelocity(Eigen::Vector3d& vel) const {
  double norm = vel.norm();
  if (norm > params_.max_velocity) {
    vel = vel / norm * params_.max_velocity;
  }
}

bool LocalPlanner::checkGoalReached(const Eigen::Vector3d& current_pos,
                                     const Eigen::Vector3d& goal_pos) const {
  return (goal_pos - current_pos).norm() < params_.goal_tolerance;
}

bool LocalPlanner::checkPathFree(const Eigen::Vector3d& from,
                                  const Eigen::Vector3d& to) const {
  if (!collision_tree_) return true;
  Eigen::Vector3d dir = to - from;
  double dist = dir.norm();
  if (dist < 0.01) return true;

  dir /= dist;
  int steps = static_cast<int>(dist / 0.1);
  steps = std::max(steps, 1);
  steps = std::min(steps, 100);

  for (int i = 0; i <= steps; ++i) {
    double t = static_cast<double>(i) * dist / steps;
    Eigen::Vector3d pt = from + dir * t;
    octomap::OcTreeKey key;
    if (!collision_tree_->coordToKeyChecked(
            static_cast<float>(pt.x()),
            static_cast<float>(pt.y()),
            static_cast<float>(pt.z()), key))
      continue;
    if (tree_mutex_) tree_mutex_->lock();
    octomap::OcTreeNode* node = collision_tree_->search(key);
    bool occupied = (node != nullptr && collision_tree_->isNodeOccupied(node));
    if (tree_mutex_) tree_mutex_->unlock();
    if (occupied) return false;
  }
  return true;
}

}  // namespace uav_path_planner
