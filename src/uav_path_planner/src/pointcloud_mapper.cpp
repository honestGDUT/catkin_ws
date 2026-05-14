#include "uav_path_planner/pointcloud_mapper.h"
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.h>
#include <octomap/Pointcloud.h>
#include <octomap_msgs/conversions.h>
#include <octomap_ros/conversions.h>

namespace uav_path_planner {

PointCloudMapper::PointCloudMapper()
  : tf_listener_(tf_buffer_), tree_(0.2) {}

bool PointCloudMapper::init(ros::NodeHandle& nh,
                            const std::string& cloud_topic,
                            const std::string& map_topic,
                            const std::string& world_frame,
                            double resolution,
                            double publish_rate) {
  world_frame_ = world_frame;
  publish_rate_ = publish_rate;

  tree_.setResolution(resolution);

  cloud_sub_ = nh.subscribe<sensor_msgs::PointCloud2>(
      cloud_topic, 1, &PointCloudMapper::cloudCallback, this);
  map_pub_ = nh.advertise<octomap_msgs::Octomap>(map_topic, 1, true);

  double period = 1.0 / publish_rate_;
  publish_timer_ = nh.createTimer(ros::Duration(period),
                                  &PointCloudMapper::publishTimer, this);

  ROS_INFO("[PointCloudMapper] Subscribing to: %s, publishing octomap to: %s, resolution: %.2f m",
           cloud_topic.c_str(), map_topic.c_str(), resolution);
  return true;
}

void PointCloudMapper::cloudCallback(const sensor_msgs::PointCloud2::ConstPtr& msg) {
  sensor_msgs::PointCloud2 transformed;
  try {
    // Use ros::Time(0) to get latest available transform (avoids timestamp mismatch)
    geometry_msgs::TransformStamped tf_stamped =
        tf_buffer_.lookupTransform(world_frame_, msg->header.frame_id,
                                   ros::Time(0), ros::Duration(0.5));
    tf2::doTransform(*msg, transformed, tf_stamped);
    transformed.header.frame_id = world_frame_;
  } catch (const tf2::TransformException& ex) {
    ROS_WARN_THROTTLE(5.0, "[PointCloudMapper] TF lookup failed: %s → %s (%s)",
                      msg->header.frame_id.c_str(), world_frame_.c_str(), ex.what());
    return;
  }

  pcl::PointCloud<pcl::PointXYZ> pcl_cloud;
  pcl::fromROSMsg(transformed, pcl_cloud);

  // Downsample for efficiency
  pcl::VoxelGrid<pcl::PointXYZ> voxel_filter;
  voxel_filter.setInputCloud(pcl_cloud.makeShared());
  voxel_filter.setLeafSize(
      static_cast<float>(tree_.getResolution()),
      static_cast<float>(tree_.getResolution()),
      static_cast<float>(tree_.getResolution()));
  pcl::PointCloud<pcl::PointXYZ> filtered;
  voxel_filter.filter(filtered);

  octomap::Pointcloud octo_cloud;
  for (const auto& pt : filtered.points) {
    if (std::isfinite(pt.x) && std::isfinite(pt.y) && std::isfinite(pt.z)) {
      octo_cloud.push_back(
          static_cast<float>(pt.x),
          static_cast<float>(pt.y),
          static_cast<float>(pt.z));
    }
  }

  {
    std::lock_guard<std::mutex> lock(tree_mutex_);
    // points already transformed to world frame, insert at origin
    tree_.insertPointCloud(octo_cloud, octomath::Vector3(0, 0, 0));
  }
}

bool PointCloudMapper::isOccupied(double x, double y, double z) const {
  octomap::OcTreeKey key;
  if (!tree_.coordToKeyChecked(x, y, z, key)) return false;
  std::lock_guard<std::mutex> lock(tree_mutex_);
  octomap::OcTreeNode* node = tree_.search(key);
  return (node != nullptr && tree_.isNodeOccupied(node));
}

void PointCloudMapper::publishTimer(const ros::TimerEvent&) {
  if (map_pub_.getNumSubscribers() == 0) return;

  octomap_msgs::Octomap msg;
  {
    std::lock_guard<std::mutex> lock(tree_mutex_);
    octomap_msgs::binaryMapToMsg(tree_, msg);
  }
  msg.header.frame_id = world_frame_;
  msg.header.stamp = ros::Time::now();
  map_pub_.publish(msg);
}

}  // namespace uav_path_planner
