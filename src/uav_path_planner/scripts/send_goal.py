#!/usr/bin/env python3

import sys
import rospy
from geometry_msgs.msg import PoseStamped

def main():
    if len(sys.argv) < 4:
        print("Usage: rosrun uav_path_planner send_goal.py <x> <y> <z> [yaw]")
        print("Example: rosrun uav_path_planner send_goal.py 5.0 0.0 3.0 0.0")
        sys.exit(1)

    x = float(sys.argv[1])
    y = float(sys.argv[2])
    z = float(sys.argv[3])
    yaw = float(sys.argv[4]) if len(sys.argv) > 4 else 0.0

    rospy.init_node('send_goal', anonymous=True)

    pub = rospy.Publisher('/uav_path_planner/goal', PoseStamped, queue_size=1)

    # Wait for publisher to connect
    rospy.sleep(0.5)

    goal = PoseStamped()
    goal.header.stamp = rospy.Time.now()
    goal.header.frame_id = 'map'
    goal.pose.position.x = x
    goal.pose.position.y = y
    goal.pose.position.z = z
    goal.pose.orientation.w = 1.0

    pub.publish(goal)
    rospy.loginfo("Goal sent: (%.2f, %.2f, %.2f, yaw=%.2f)", x, y, z, yaw)
    rospy.sleep(0.5)

if __name__ == '__main__':
    main()
