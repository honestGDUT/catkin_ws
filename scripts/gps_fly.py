#!/usr/bin/env python3

import rospy
import math
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State, GlobalPositionTarget
from mavros_msgs.srv import CommandBool, SetMode
from sensor_msgs.msg import NavSatFix

class DroneController:
    def __init__(self):
        # 初始化ROS节点
        rospy.init_node('drone_gps_controller', anonymous=True)
        
        # 无人机当前状态
        self.current_state = State()
        self.current_global_pos = NavSatFix()
        
        # 目标GPS坐标（示例坐标，需要根据实际情况修改）
        self.target_latitude = 47.398  # 目标纬度
        self.target_longitude = 8.546   # 目标经度
        self.target_altitude = 20.0     # 目标高度（相对高度，米）
        
        # 设置发布频率
        self.rate = rospy.Rate(10)  # 10Hz
        
        # 创建发布器 - 发布全局位置目标
        self.global_pos_pub = rospy.Publisher('/iris_0/mavros/setpoint_position/global', 
                                              GlobalPositionTarget, queue_size=10)
        
        # 创建订阅器 - 订阅无人机状态和GPS位置
        rospy.Subscriber('/iris_0/mavros/state', State, self.state_cb)
        rospy.Subscriber('/iris_0/mavros/global_position/global', NavSatFix, self.global_pos_cb)
        
        # 创建服务客户端 - 用于设置模式和解锁
        rospy.wait_for_service('/iris_0/mavros/cmd/arming')
        self.arming_client = rospy.ServiceProxy('/iris_0/mavros/cmd/arming', CommandBool)
        
        rospy.wait_for_service('/iris_0/mavros/set_mode')
        self.set_mode_client = rospy.ServiceProxy('/iris_0/mavros/set_mode', SetMode)
        
    def state_cb(self, msg):
        """回调函数：更新无人机状态"""
        self.current_state = msg
        
    def global_pos_cb(self, msg):
        """回调函数：更新无人机GPS位置"""
        self.current_global_pos = msg
        
    def set_mode(self, mode):
        """设置无人机飞行模式"""
        try:
            response = self.set_mode_client(0, mode)  # 0是自定义模式，mode是模式名称
            rospy.loginfo("Set mode %s: %s", mode, response.mode_sent)
            return response.mode_sent
        except rospy.ServiceException as e:
            rospy.logerr("Set mode service call failed: %s", e)
            return False
            
    def arm_drone(self, arm):
        """解锁或锁定无人机"""
        try:
            response = self.arming_client(arm)
            rospy.loginfo("Arming %s: %s", arm, response.success)
            return response.success
        except rospy.ServiceException as e:
            rospy.logerr("Arming service call failed: %s", e)
            return False
            
    def calculate_distance(self, lat1, lon1, lat2, lon2):
        """计算两个GPS坐标之间的距离（米）"""
        # 将十进制度数转换为弧度
        lat1, lon1, lat2, lon2 = map(math.radians, [lat1, lon1, lat2, lon2])
        
        # Haversine公式
        dlon = lon2 - lon1
        dlat = lat2 - lat1
        a = math.sin(dlat/2)**2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon/2)**2
        c = 2 * math.asin(math.sqrt(a))
        r = 6371000  # 地球平均半径，单位米
        return c * r
        
    def run(self):
        """主运行函数"""
        rospy.loginfo("等待飞控连接...")
        
        # 等待飞控连接
        while not rospy.is_shutdown() and not self.current_state.connected:
            self.rate.sleep()
            
        rospy.loginfo("飞控已连接")
        

        # 创建目标位置消息
        target = GlobalPositionTarget()
        target.header.stamp = rospy.Time.now()
        target.coordinate_frame = GlobalPositionTarget.FRAME_GLOBAL_REL_ALT
        target.type_mask = 0  # 使用位置控制
        target.latitude = self.target_latitude
        target.longitude = self.target_longitude
        target.altitude = self.target_altitude

        # 关键修改：在切换模式和解锁前，以足够高的频率持续发布目标点
        rospy.loginfo("持续发布目标点以准备Offboard模式...")
        for i in range(100):  # 先发布100次，约10秒（根据你的频率调整）
            if rospy.is_shutdown():
                return
            target.header.stamp = rospy.Time.now()
            self.global_pos_pub.publish(target)
            self.rate.sleep()

        # 尝试切换到Offboard模式
        last_request = rospy.Time.now()
        if self.set_mode("OFFBOARD"):
            rospy.loginfo("Offboard模式已启用")
        else:
            rospy.logerr("无法切换到Offboard模式")
            return

        # 尝试解锁无人机
        if self.arm_drone(True):
            rospy.loginfo("无人机已解锁")
        else:
            rospy.logerr("无法解锁无人机")
            return

        # 主循环 - 持续发布目标点
        rospy.loginfo("开始执行GPS指点飞行...")
        while not rospy.is_shutdown():
            # 计算距离、检查是否到达目标点等逻辑...
            # 即使到达目标点，也需要继续发布当前目标点或悬停点以维持控制

            # 持续发布目标点
            target.header.stamp = rospy.Time.now()
            self.global_pos_pub.publish(target)

            self.rate.sleep()
            
        # 任务完成，切换回悬停模式并降落
        rospy.loginfo("任务完成，切换回悬停模式")
        self.set_mode("AUTO.LAND")
        
        # 等待一段时间后锁定无人机
        rospy.sleep(10)
        self.arm_drone(False)
        rospy.loginfo("无人机已锁定")

if __name__ == '__main__':
    try:
        controller = DroneController()
        controller.run()
    except rospy.ROSInterruptException:
        pass