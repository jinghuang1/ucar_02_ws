#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
障碍物避障节点
处理巡线过程中的障碍物避障
"""

import rospy
from std_msgs.msg import String
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
import numpy as np
import json


class ObstacleAvoider:
    """障碍物避障节点"""

    def __init__(self):
        rospy.init_node('obstacle_avoider', anonymous=True)

        self.debug = rospy.get_param('~debug', False)

        # 避障参数
        self.safety_distance = 0.3  # 安全距离 (m)
        self.max_avoidance_time = 10.0  # 最大避障时间 (秒)
        self.recovery_time = 2.0  # 恢复时间 (秒)

        # 状态变量
        self.obstacle_detected = False
        self.avoidance_active = False
        self.avoidance_start_time = 0
        self.last_scan = None
        self.current_cmd_vel = Twist()

        # 发布者
        self.cmd_vel_pub = rospy.Publisher('/cmd_vel_obstacle', Twist, queue_size=10)
        self.status_pub = rospy.Publisher('/navigation/obstacle_status', String, queue_size=10)

        # 订阅者
        rospy.Subscriber('/scan', LaserScan, self.scan_callback)
        rospy.Subscriber('/cmd_vel', Twist, self.cmd_vel_callback)
        rospy.Subscriber('/task_state', String, self.task_state_callback)

        rospy.loginfo("障碍物避障节点已启动")

    def scan_callback(self, msg):
        """激光雷达扫描回调"""
        self.last_scan = msg

        # 检查前方障碍物
        if not self.avoidance_active:
            self.check_obstacles(msg)

    def cmd_vel_callback(self, msg):
        """速度命令回调"""
        self.current_cmd_vel = msg

    def task_state_callback(self, msg):
        """任务状态回调"""
        # 只在巡线模式下启用避障
        self.avoidance_active = (msg.data == "LINE_FOLLOWING")

    def check_obstacles(self, scan):
        """检查障碍物"""
        if not scan.ranges:
            return

        # 获取前方区域的距离
        num_ranges = len(scan.ranges)
        front_start = int(num_ranges * 0.4)  # 前方40%区域
        front_end = int(num_ranges * 0.6)    # 前方60%区域

        front_ranges = scan.ranges[front_start:front_end]
        valid_ranges = [r for r in front_ranges if scan.range_min < r < scan.range_max]

        if valid_ranges:
            min_distance = min(valid_ranges)

            if min_distance < self.safety_distance:
                self.obstacle_detected = True
                self.start_avoidance()
            else:
                self.obstacle_detected = False
        else:
            self.obstacle_detected = False

    def start_avoidance(self):
        """开始避障"""
        if not self.avoidance_active:
            self.avoidance_active = True
            self.avoidance_start_time = rospy.Time.now().to_sec()

            rospy.loginfo("检测到障碍物，开始避障")
            self.publish_status('avoiding')

    def perform_avoidance(self):
        """执行避障动作"""
        if not self.last_scan or not self.last_scan.ranges:
            return

        scan = self.last_scan
        num_ranges = len(scan.ranges)

        # 分析左右两侧的距离
        left_start = int(num_ranges * 0.1)
        left_end = int(num_ranges * 0.3)
        right_start = int(num_ranges * 0.7)
        right_end = int(num_ranges * 0.9)

        left_ranges = scan.ranges[left_start:left_end]
        right_ranges = scan.ranges[right_start:right_end]

        left_valid = [r for r in left_ranges if scan.range_min < r < scan.range_max]
        right_valid = [r for r in right_ranges if scan.range_min < r < scan.range_max]

        left_avg = np.mean(left_valid) if left_valid else float('inf')
        right_avg = np.mean(right_valid) if right_valid else float('inf')

        # 选择更安全的一侧
        twist = Twist()

        if left_avg > right_avg and left_avg > self.safety_distance * 2:
            # 左侧更安全，向左转
            twist.linear.x = 0.1
            twist.angular.z = 0.5
            rospy.loginfo("向左避障")
        elif right_avg > self.safety_distance * 2:
            # 右侧更安全，向右转
            twist.linear.x = 0.1
            twist.angular.z = -0.5
            rospy.loginfo("向右避障")
        else:
            # 两侧都不安全，后退
            twist.linear.x = -0.1
            twist.angular.z = 0.0
            rospy.loginfo("后退避障")

        self.cmd_vel_pub.publish(twist)

        # 检查避障时间
        current_time = rospy.Time.now().to_sec()
        if current_time - self.avoidance_start_time > self.max_avoidance_time:
            rospy.logwarn("避障超时，尝试恢复")
            self.try_recovery()

    def try_recovery(self):
        """尝试恢复"""
        # 停止并等待
        twist = Twist()
        twist.linear.x = 0
        twist.angular.z = 0
        self.cmd_vel_pub.publish(twist)

        rospy.sleep(self.recovery_time)

        # 重新检查障碍物
        if self.last_scan:
            self.check_obstacles(self.last_scan)

        if not self.obstacle_detected:
            self.avoidance_active = False
            rospy.loginfo("避障完成，恢复巡线")
            self.publish_status('recovered')
        else:
            rospy.logwarn("障碍物仍然存在，继续避障")

    def check_avoidance_completion(self):
        """检查避障是否完成"""
        if not self.last_scan or not self.avoidance_active:
            return

        # 检查前方是否安全
        scan = self.last_scan
        num_ranges = len(scan.ranges)
        front_start = int(num_ranges * 0.4)
        front_end = int(num_ranges * 0.6)

        front_ranges = scan.ranges[front_start:front_end]
        valid_ranges = [r for r in front_ranges if scan.range_min < r < scan.range_max]

        if valid_ranges:
            min_distance = min(valid_ranges)
            if min_distance > self.safety_distance * 1.5:  # 安全距离的1.5倍
                self.avoidance_active = False
                self.obstacle_detected = False
                rospy.loginfo("避障完成，前方安全")
                self.publish_status('completed')

                # 恢复原始速度
                self.cmd_vel_pub.publish(self.current_cmd_vel)

    def publish_status(self, status):
        """发布避障状态"""
        msg = String()
        msg.data = json.dumps({
            'status': status,
            'timestamp': rospy.Time.now().to_sec(),
            'obstacle_detected': self.obstacle_detected
        }, ensure_ascii=False)
        self.status_pub.publish(msg)

    def run(self):
        """主循环"""
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            if self.avoidance_active:
                self.perform_avoidance()
                self.check_avoidance_completion()
            rate.sleep()


if __name__ == '__main__':
    try:
        avoider = ObstacleAvoider()
        avoider.run()
    except rospy.ROSInterruptException:
        pass
