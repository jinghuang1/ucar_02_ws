#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
导航管理节点
负责目标点导航和状态管理
"""

import rospy
import actionlib
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped, Twist
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from nav_msgs.msg import Odometry, Path
import json
import math


class NavigationManager:
    """导航管理节点"""

    def __init__(self):
        rospy.init_node('navigation_manager', anonymous=True)

        self.debug = rospy.get_param('~debug', False)

        # 加载导航参数
        self.areas = rospy.get_param('~areas', {})

        # 状态变量
        self.current_goal = None
        self.current_area = None
        self.navigation_active = False
        self.current_pose = None

        # move_base客户端
        self.move_base_client = actionlib.SimpleActionClient('move_base', MoveBaseAction)
        rospy.loginfo("等待move_base服务器...")
        self.move_base_client.wait_for_server()
        rospy.loginfo("move_base服务器已连接")

        # 发布者
        self.status_pub = rospy.Publisher('/navigation/status', String, queue_size=10)
        self.cmd_vel_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)

        # 订阅者
        rospy.Subscriber('/voice/command', String, self.voice_command_callback)
        rospy.Subscriber('/task_state', String, self.task_state_callback)
        rospy.Subscriber('/odom', Odometry, self.odom_callback)
        rospy.Subscriber('/vision/line_status', String, self.line_status_callback)

        rospy.loginfo("导航管理节点已启动")

    def odom_callback(self, msg):
        """里程计回调"""
        self.current_pose = msg.pose.pose

    def voice_command_callback(self, msg):
        """语音命令回调"""
        try:
            data = json.loads(msg.data)
            goal_name = data.get('goal', '')

            if goal_name:
                self.navigate_to_area(goal_name)

        except json.JSONDecodeError:
            rospy.logwarn("语音命令解析失败")

    def task_state_callback(self, msg):
        """任务状态回调"""
        task_state = msg.data

        # 根据任务状态自动导航到相应区域
        area_mapping = {
            "WAKE_UP": "start",
            "TASK_RECEIVE": "task_receive",
            "PICKING_REAL": "pick_area",
            "PICKING_SIM": "wait_area",
            "ROAD_SIGN_RECOGNITION": "road_sign",
            "LINE_FOLLOWING": "delivery_entry_1",  # 根据路标选择
            "DELIVERY": "goal"
        }

        area_name = area_mapping.get(task_state)
        if area_name and area_name != self.current_area:
            self.navigate_to_area(area_name)

    def line_status_callback(self, msg):
        """巡线状态回调"""
        if self.current_area == "line_following":
            try:
                data = json.loads(msg.data)
                if data.get('detected', False):
                    # 巡线模式下，根据视觉巡线结果调整速度
                    self.adjust_speed_for_line_following(data)
            except json.JSONDecodeError:
                pass

    def navigate_to_area(self, area_name):
        """导航到指定区域"""
        if area_name not in self.areas:
            rospy.logwarn(f"未知区域: {area_name}")
            return

        area_pose = self.areas[area_name]
        rospy.loginfo(f"导航到区域: {area_name}, 位置: {area_pose}")

        # 创建目标
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = "map"
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = area_pose[0]
        goal.target_pose.pose.position.y = area_pose[1]
        goal.target_pose.pose.position.z = area_pose[2]

        # 设置方向
        from tf.transformations import quaternion_from_euler
        q = quaternion_from_euler(0, 0, 0)  # 默认朝向
        goal.target_pose.pose.orientation.x = q[0]
        goal.target_pose.pose.orientation.y = q[1]
        goal.target_pose.pose.orientation.z = q[2]
        goal.target_pose.pose.orientation.w = q[3]

        # 发送目标
        self.move_base_client.send_goal(goal,
                                        done_cb=self.navigation_done_callback,
                                        active_cb=self.navigation_active_callback,
                                        feedback_cb=self.navigation_feedback_callback)

        self.current_goal = area_name
        self.current_area = area_name
        self.navigation_active = True

    def navigation_active_callback(self):
        """导航激活回调"""
        rospy.loginfo(f"开始导航到: {self.current_goal}")
        self.publish_status('navigating')

    def navigation_feedback_callback(self, feedback):
        """导航反馈回调"""
        # 可以在这里处理导航反馈
        pass

    def navigation_done_callback(self, state, result):
        """导航完成回调"""
        self.navigation_active = False

        if state == actionlib.GoalStatus.SUCCEEDED:
            rospy.loginfo(f"成功到达: {self.current_goal}")
            self.publish_status('arrived')

            # 到达后停止
            self.stop_robot()
        else:
            rospy.logwarn(f"导航失败: {self.current_goal}, 状态: {state}")
            self.publish_status('failed')

    def adjust_speed_for_line_following(self, line_data):
        """根据巡线结果调整速度"""
        # 这里可以根据巡线误差调整速度
        # 当前使用固定速度，由视觉巡线节点控制
        pass

    def stop_robot(self):
        """停止机器人"""
        twist = Twist()
        twist.linear.x = 0
        twist.angular.z = 0
        self.cmd_vel_pub.publish(twist)

    def publish_status(self, status):
        """发布导航状态"""
        msg = String()
        msg.data = status
        self.status_pub.publish(msg)

    def calculate_distance(self, pose1, pose2):
        """计算两点之间的距离"""
        if pose1 is None or pose2 is None:
            return float('inf')

        dx = pose1.position.x - pose2.position.x
        dy = pose1.position.y - pose2.position.y
        return math.sqrt(dx*dx + dy*dy)

    def run(self):
        """主循环"""
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            rate.sleep()


if __name__ == '__main__':
    try:
        manager = NavigationManager()
        manager.run()
    except rospy.ROSInterruptException:
        pass
