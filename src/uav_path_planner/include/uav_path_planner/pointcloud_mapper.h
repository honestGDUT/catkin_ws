#pragma once

#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <octomap_msgs/Octomap.h>
#include <octomap/OcTree.h>
#include <tf2_ros/transform_listener.h>
#include <mutex>
#include <string>

namespace uav_path_planner {

class PointCloudMapper {
 public:
  PointCloudMapper();
  ~PointCloudMapper() = default;

  bool init(ros::NodeHandle& nh, const std::string& cloud_topic,
            const std::string& map_topic, const std::string& world_frame,
            double resolution, double publish_rate);

  octomap::OcTree* getTree() { return &tree_; }
  const octomap::OcTree* getTree() const { return &tree_; }

  bool isOccupied(double x, double y, double z) const;
  std::mutex& mutex() { return tree_mutex_; }

 private:
  void cloudCallback(const sensor_msgs::PointCloud2::ConstPtr& msg);
  void publishTimer(const ros::TimerEvent&);

  ros::Subscriber cloud_sub_;
  ros::Publisher map_pub_;
  ros::Timer publish_timer_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  octomap::OcTree tree_;
  std::string world_frame_;
  double publish_rate_;
  mutable std::mutex tree_mutex_;
};

}  // namespace uav_path_planner
