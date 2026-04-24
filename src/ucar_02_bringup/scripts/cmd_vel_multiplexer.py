#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
cmd_vel 多路复用器
仲裁多个速度命令源，优先级: 避障 > 视觉巡线 > 导航(move_base)
"""

import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import String, Bool


class CmdVelMultiplexer:
    """cmd_vel 多路复用器"""

    def __init__(self):
        rospy.init_node('cmd_vel_multiplexer', anonymous=True)

        # 超时设置
        self.obstacle_timeout = rospy.Duration(0.5)
        self.line_timeout = rospy.Duration(0.3)
        self.nav_timeout = rospy.Duration(1.0)

        # 各源的最新命令和时间戳
        self.obstacle_cmd = None
        self.line_cmd = None
        self.nav_cmd = None
        self.obstacle_stamp = rospy.Time(0)
        self.line_stamp = rospy.Time(0)
        self.nav_stamp = rospy.Time(0)

        # 优先级模式
        self.obstacle_active = False
        self.line_following_active = False

        # 发布者 — 统一的 cmd_vel 输出
        self.cmd_vel_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)

        # 订阅者 — 四个来源
        rospy.Subscriber('/cmd_vel_nav', Twist, self.nav_cmd_callback)
        rospy.Subscriber('/cmd_vel_line', Twist, self.line_cmd_callback)
        rospy.Subscriber('/cmd_vel_obstacle', Twist, self.obstacle_cmd_callback)

        # 模式状态订阅
        rospy.Subscriber('/task_state', String, self.task_state_callback)
        rospy.Subscriber('/navigation/obstacle_status', String, self.obstacle_status_callback)

        rospy.loginfo("cmd_vel 多路复用器已启动")

    def task_state_callback(self, msg):
        """跟踪任务状态，判断是否在线跟随模式"""
        self.line_following_active = (msg.data == "LINE_FOLLOWING")

    def obstacle_status_callback(self, msg):
        """跟踪避障状态"""
        self.obstacle_active = (msg.data == "active")

    def nav_cmd_callback(self, msg):
        self.nav_cmd = msg
        self.nav_stamp = rospy.Time.now()

    def line_cmd_callback(self, msg):
        self.line_cmd = msg
        self.line_stamp = rospy.Time.now()

    def obstacle_cmd_callback(self, msg):
        self.obstacle_cmd = msg
        self.obstacle_stamp = rospy.Time.now()

    def select_command(self):
        """按优先级选择: 避障 > 视觉巡线 > 导航"""
        now = rospy.Time.now()

        # 检查避障 (最高优先级)
        if self.obstacle_cmd is not None and \
           (now - self.obstacle_stamp) < self.obstacle_timeout and \
           (self.obstacle_cmd.linear.x != 0 or self.obstacle_cmd.angular.z != 0):
            return self.obstacle_cmd

        # 检查巡线 (中优先级)
        if self.line_following_active and self.line_cmd is not None and \
           (now - self.line_stamp) < self.line_timeout:
            return self.line_cmd

        # 默认使用导航命令 (最低优先级)
        if self.nav_cmd is not None and \
           (now - self.nav_stamp) < self.nav_timeout:
            return self.nav_cmd

        # 没有任何有效命令，返回停止
        stop = Twist()
        return stop

    def run(self):
        rate = rospy.Rate(30)
        while not rospy.is_shutdown():
            selected = self.select_command()
            self.cmd_vel_pub.publish(selected)
            rate.sleep()


if __name__ == '__main__':
    try:
        mux = CmdVelMultiplexer()
        mux.run()
    except rospy.ROSInterruptException:
        pass
