#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
视觉巡线节点
基于现有C++代码的Python实现
"""

import rospy
from std_msgs.msg import String
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge
import cv2
import numpy as np
import json


class LineFollower:
    """视觉巡线节点"""

    def __init__(self):
        rospy.init_node('line_follower', anonymous=True)

        self.debug = rospy.get_param('~debug', False)

        # 加载巡线参数
        self.enabled = rospy.get_param('~line_following/enabled', True)
        self.roi = rospy.get_param('~line_following/roi', [0, 240, 640, 240])
        self.line_color = rospy.get_param('~line_following/line_color', 'white')
        self.line_width_range = rospy.get_param('~line_following/line_width_range', [10, 30])
        pid_params = rospy.get_param('~line_following/pid', {})
        self.kp = pid_params.get('kp', 0.5)
        self.ki = pid_params.get('ki', 0.01)
        self.kd = pid_params.get('kd', 0.1)

        # 图像处理参数
        self.resize_factor = rospy.get_param('~image_processing/resize_factor', 0.5)
        self.blur_kernel = rospy.get_param('~image_processing/blur_kernel', 5)
        self.canny_threshold1 = rospy.get_param('~image_processing/canny_threshold1', 50)
        self.canny_threshold2 = rospy.get_param('~image_processing/canny_threshold2', 150)

        # 初始化
        self.bridge = CvBridge()

        # PID控制变量
        self.last_error = 0
        self.integral = 0
        self.last_filtered_error = 0

        # 发布者
        self.cmd_vel_pub = rospy.Publisher('/cmd_vel_line', Twist, queue_size=10)
        self.result_pub = rospy.Publisher('/vision/line_result', String, queue_size=10)

        # 订阅者
        rospy.Subscriber('/usb_cam/image_raw', Image, self.image_callback)
        rospy.Subscriber('/vision/status', String, self.vision_status_callback)

        # 状态变量
        self.active = False
        self.line_detected = False
        self.line_center = 0

        rospy.loginfo("视觉巡线节点已启动")

    def vision_status_callback(self, msg):
        """视觉状态回调"""
        self.active = (msg.data == "line_following")
        if self.active:
            rospy.loginfo("视觉巡线模式激活")
            self.line_detected = False
            self.line_center = 0

    def image_callback(self, msg):
        """图像回调"""
        if not self.active or not self.enabled:
            return

        try:
            # 转换图像
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")

            # 提取ROI
            x, y, w, h = self.roi
            roi = cv_image[y:y+h, x:x+w]

            # 检测巡线
            line_info = self.detect_line(roi)

            if line_info['detected']:
                self.line_detected = True
                self.line_center = line_info['center']

                # 计算控制命令
                twist = self.calculate_control(line_info)

                # 发布控制命令
                self.cmd_vel_pub.publish(twist)

                # 发布巡线结果
                self.publish_result(line_info)

                # 可视化
                if self.debug:
                    self.visualize_detection(cv_image, roi, line_info, twist)

            else:
                self.line_detected = False
                # 未检测到线时停止
                self.stop_robot()

        except Exception as e:
            rospy.logerr(f"巡线处理错误: {e}")

    def detect_line(self, image):
        """检测巡线"""
        height, width = image.shape[:2]

        # 转换为灰度图
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

        # 高斯模糊
        blurred = cv2.GaussianBlur(gray, (self.blur_kernel, self.blur_kernel), 0)

        # 根据线颜色选择阈值
        if self.line_color == 'white':
            # 白色线检测
            _, binary = cv2.threshold(blurred, 200, 255, cv2.THRESH_BINARY)
        else:
            # 黑色线检测
            _, binary = cv2.threshold(blurred, 50, 255, cv2.THRESH_BINARY_INV)

        # 形态学操作
        kernel = np.ones((5, 5), np.uint8)
        binary = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, kernel)
        binary = cv2.morphologyEx(binary, cv2.MORPH_OPEN, kernel)

        # 寻找轮廓
        contours, _ = cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        line_contours = []
        for contour in contours:
            # 计算轮廓面积和边界框
            area = cv2.contourArea(contour)
            x, y, w, h = cv2.boundingRect(contour)

            # 筛选符合线宽范围的轮廓
            if (self.line_width_range[0] <= w <= self.line_width_range[1] and
                area > 100):  # 最小面积
                line_contours.append(contour)

        if line_contours:
            # 合并所有线轮廓
            all_points = np.vstack(line_contours)
            x, y, w, h = cv2.boundingRect(all_points)

            # 计算线中心
            center_x = x + w // 2
            center_y = y + h // 2

            return {
                'detected': True,
                'center': center_x,
                'width': w,
                'height': h,
                'area': w * h,
                'contours': len(line_contours)
            }
        else:
            return {
                'detected': False,
                'center': width // 2,
                'width': 0,
                'height': 0,
                'area': 0,
                'contours': 0
            }

    def calculate_control(self, line_info):
        """计算控制命令"""
        width = self.roi[2]  # ROI宽度
        center_x = line_info['center']

        # 计算误差（相对于中心）
        error = center_x - width // 2

        # 输入滤波
        filtered_error = 0.7 * error + 0.3 * self.last_filtered_error
        self.last_filtered_error = filtered_error

        # 死区处理
        deadzone = 10
        if abs(filtered_error) < deadzone:
            filtered_error = 0
        else:
            filtered_error = filtered_error - deadzone if filtered_error > 0 else filtered_error + deadzone

        # PID控制
        self.integral += filtered_error
        derivative = filtered_error - self.last_error

        # 积分限幅
        integral_limit = 100
        self.integral = max(-integral_limit, min(integral_limit, self.integral))

        # 计算转向角
        steering = self.kp * filtered_error + self.ki * self.integral + self.kd * derivative

        # 限幅
        max_steering = 1.0
        steering = max(-max_steering, min(max_steering, steering))

        # 创建Twist消息
        twist = Twist()
        twist.linear.x = 0.2  # 固定线速度
        twist.angular.z = -steering * 0.5  # 缩放因子

        # 角速度限幅
        max_angular = 0.5
        twist.angular.z = max(-max_angular, min(max_angular, twist.angular.z))

        self.last_error = filtered_error

        return twist

    def stop_robot(self):
        """停止机器人"""
        twist = Twist()
        twist.linear.x = 0
        twist.angular.z = 0
        self.cmd_vel_pub.publish(twist)

    def publish_result(self, line_info):
        """发布巡线结果"""
        result = {
            'timestamp': rospy.Time.now().to_sec(),
            'detected': line_info['detected'],
            'center': line_info['center'],
            'width': line_info['width'],
            'error': line_info['center'] - self.roi[2] // 2,
            'status': 'following'
        }

        msg = String()
        msg.data = json.dumps(result, ensure_ascii=False)
        self.result_pub.publish(msg)

    def visualize_detection(self, image, roi, line_info, twist):
        """可视化检测结果"""
        # 绘制ROI区域
        x, y, w, h = self.roi
        cv2.rectangle(image, (x, y), (x + w, y + h), (0, 255, 0), 2)

        # 绘制线中心
        if line_info['detected']:
            center_x = line_info['center'] + x
            center_y = y + h // 2
            cv2.circle(image, (center_x, center_y), 5, (0, 0, 255), -1)

            # 绘制图像中心
            roi_center_x = x + w // 2
            cv2.circle(image, (roi_center_x, center_y), 5, (255, 0, 0), -1)

            # 绘制误差线
            cv2.line(image, (roi_center_x, center_y), (center_x, center_y), (255, 255, 0), 2)

        # 显示控制信息
        info_text = f"Linear: {twist.linear.x:.2f}, Angular: {twist.angular.z:.2f}"
        cv2.putText(image, info_text, (10, 30),
                   cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

        # 显示图像
        cv2.imshow("Line Following", image)
        cv2.waitKey(1)

    def run(self):
        """主循环"""
        if self.debug:
            cv2.namedWindow("Line Following", cv2.WINDOW_NORMAL)

        rate = rospy.Rate(30)
        while not rospy.is_shutdown():
            rate.sleep()

        if self.debug:
            cv2.destroyAllWindows()


if __name__ == '__main__':
    try:
        follower = LineFollower()
        follower.run()
    except rospy.ROSInterruptException:
        pass
