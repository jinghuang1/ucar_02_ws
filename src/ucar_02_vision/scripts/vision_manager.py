#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
视觉管理节点
协调二维码识别、物体识别、路标识别和视觉巡线
"""

import rospy
from std_msgs.msg import String
from sensor_msgs.msg import Image
import json


class VisionManager:
    """视觉管理节点"""

    def __init__(self):
        rospy.init_node('vision_manager', anonymous=True)

        self.debug = rospy.get_param('~debug', False)

        # 加载配置参数
        self.qrcode_enabled = rospy.get_param('~qrcode/enabled', True)
        self.object_enabled = rospy.get_param('~object/enabled', True)
        self.road_sign_enabled = rospy.get_param('~road_sign/enabled', True)
        self.line_following_enabled = rospy.get_param('~line_following/enabled', True)

        # 状态变量
        self.current_mode = "idle"  # idle, qrcode, object, road_sign, line_following
        self.qrcode_result = None
        self.object_results = []
        self.road_sign_result = None
        self.line_status = None

        # 发布者
        self.qrcode_pub = rospy.Publisher('/vision/qrcode', String, queue_size=10)
        self.object_pub = rospy.Publisher('/vision/object', String, queue_size=10)
        self.road_sign_pub = rospy.Publisher('/vision/road_sign', String, queue_size=10)
        self.line_status_pub = rospy.Publisher('/vision/line_status', String, queue_size=10)
        self.vision_status_pub = rospy.Publisher('/vision/status', String, queue_size=10)

        # 订阅者
        rospy.Subscriber('/vision/qrcode_result', String, self.qrcode_result_callback)
        rospy.Subscriber('/vision/object_result', String, self.object_result_callback)
        rospy.Subscriber('/vision/road_sign_result', String, self.road_sign_result_callback)
        rospy.Subscriber('/vision/line_result', String, self.line_result_callback)
        rospy.Subscriber('/task_state', String, self.task_state_callback)

        rospy.loginfo("视觉管理节点已启动")

    def task_state_callback(self, msg):
        """任务状态回调，根据任务状态切换视觉模式"""
        task_state = msg.data

        mode_mapping = {
            "TASK_RECEIVE": "qrcode",
            "PICKING_REAL": "object",
            "ROAD_SIGN_RECOGNITION": "road_sign",
            "LINE_FOLLOWING": "line_following",
        }

        new_mode = mode_mapping.get(task_state, "idle")

        if new_mode != self.current_mode:
            rospy.loginfo(f"视觉模式切换: {self.current_mode} -> {new_mode}")
            self.current_mode = new_mode
            self.publish_mode_command()

    def publish_mode_command(self):
        """发布模式切换命令"""
        mode_msg = String()
        mode_msg.data = self.current_mode

        # 发布到各个视觉节点
        self.vision_status_pub.publish(mode_msg)

    def qrcode_result_callback(self, msg):
        """二维码识别结果回调"""
        try:
            data = json.loads(msg.data)
            self.qrcode_result = data

            # 转发到主控制器
            qrcode_msg = String()
            qrcode_msg.data = msg.data
            self.qrcode_pub.publish(qrcode_msg)

            rospy.loginfo(f"二维码识别结果: {data}")

        except json.JSONDecodeError:
            rospy.logwarn("二维码结果解析失败")

    def object_result_callback(self, msg):
        """物体识别结果回调"""
        try:
            data = json.loads(msg.data)
            self.object_results.append(data)

            # 转发到主控制器
            object_msg = String()
            object_msg.data = msg.data
            self.object_pub.publish(object_msg)

            rospy.loginfo(f"物体识别结果: {data}")

        except json.JSONDecodeError:
            rospy.logwarn("物体识别结果解析失败")

    def road_sign_result_callback(self, msg):
        """路标识别结果回调"""
        try:
            data = json.loads(msg.data)
            self.road_sign_result = data

            # 转发到主控制器
            road_sign_msg = String()
            road_sign_msg.data = msg.data
            self.road_sign_pub.publish(road_sign_msg)

            rospy.loginfo(f"路标识别结果: {data}")

        except json.JSONDecodeError:
            rospy.logwarn("路标识别结果解析失败")

    def line_result_callback(self, msg):
        """巡线结果回调"""
        try:
            data = json.loads(msg.data)
            self.line_status = data

            # 转发到导航模块
            line_msg = String()
            line_msg.data = msg.data
            self.line_status_pub.publish(line_msg)

        except json.JSONDecodeError:
            rospy.logwarn("巡线结果解析失败")

    def run(self):
        """主循环"""
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            rate.sleep()


if __name__ == '__main__':
    try:
        manager = VisionManager()
        manager.run()
    except rospy.ROSInterruptException:
        pass
