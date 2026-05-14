#include <ros/ros.h>
#include <signal.h>
#include "uav_path_planner/planner_node.h"

static uav_path_planner::PlannerNode* g_node = nullptr;

void sigintHandler(int sig) {
  ROS_INFO("[uav_path_planner] Shutting down...");
  if (g_node) {
    g_node->stop();
  }
  ros::shutdown();
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "uav_path_planner", ros::init_options::NoSigintHandler);
  signal(SIGINT, sigintHandler);

  uav_path_planner::PlannerNode node;
  g_node = &node;

  if (!node.init()) {
    ROS_ERROR("[uav_path_planner] Failed to initialize planner node");
    return 1;
  }

  ROS_INFO("[uav_path_planner] Planner node started successfully");
  ros::spin();

  return 0;
}
