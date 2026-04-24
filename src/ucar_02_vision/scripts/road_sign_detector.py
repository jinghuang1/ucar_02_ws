#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
路标识别节点 — 红绿灯识别
基于 HSV 颜色分割 + 圆形检测的组合方法
"""

import rospy
from std_msgs.msg import String
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np
import json
import os


class RoadSignDetector:
    """路标识别节点 — 颜色分割 + 形状检测"""

    def __init__(self):
        rospy.init_node('road_sign_detector', anonymous=True)
        self.debug = rospy.get_param('~debug', False)
        self.enabled = rospy.get_param('~road_sign/enabled', True)
        self.color_ranges = rospy.get_param('~road_sign/color_ranges', {})
        self.circularity_threshold = rospy.get_param('~road_sign/circularity_threshold', 0.6)
        self.min_circle_area = rospy.get_param('~road_sign/min_circle_area', 200)
        template_path = rospy.get_param('~road_sign/template_path', '')
        self.match_threshold = rospy.get_param('~road_sign/match_threshold', 0.7)
        self.signs_config = rospy.get_param('~road_sign/signs', [])

        self.bridge = CvBridge()
        self.templates = {}
        self.sign_colors = {}
        self.load_templates(template_path)

        self.result_pub = rospy.Publisher('/vision/road_sign_result', String, queue_size=10)

        rospy.Subscriber('/usb_cam/image_raw', Image, self.image_callback)
        rospy.Subscriber('/vision/status', String, self.vision_status_callback)

        self.active = False
        self.detected_sign = None
        rospy.loginfo("路标识别节点已启动 (颜色分割+形状检测)")

    def load_templates(self, template_path):
        """加载路标模板图像"""
        try:
            if template_path:
                template_path = os.path.expanduser(template_path)
            if template_path and os.path.isdir(template_path):
                for sign_config in self.signs_config:
                    name = sign_config.get('name', '')
                    color = sign_config.get('color', '')
                    for ext in ['.png', '.jpg', '.jpeg']:
                        file_path = os.path.join(template_path, name + ext)
                        if os.path.exists(file_path):
                            template = cv2.imread(file_path, cv2.IMREAD_COLOR)
                            if template is not None:
                                self.templates[name] = template
                                self.sign_colors[name] = color
                                rospy.loginfo(f"加载路标模板: {name}")
                            break
            if not self.templates:
                rospy.loginfo("未找到模板文件，将使用颜色+形状检测方法")
        except Exception as e:
            rospy.logwarn(f"模板加载失败: {e}，使用颜色+形状检测方法")

    def vision_status_callback(self, msg):
        self.active = (msg.data == "road_sign")
        if self.active:
            rospy.loginfo("路标识别模式激活")
            self.detected_sign = None

    def image_callback(self, msg):
        if not self.active or not self.enabled:
            return
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            result = self.detect_traffic_light(cv_image)

            if result and result['color'] == 'green':
                self.detected_sign = result
                self.publish_result(result)
                self.active = False  # 识别到绿灯后完成识别

            if self.debug:
                self.visualize(cv_image, result)

        except Exception as e:
            rospy.logerr(f"路标识别错误: {e}")

    def detect_traffic_light(self, image):
        """检测红绿灯: 颜色分割 + 圆形轮廓检测"""
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        height, width = image.shape[:2]

        for sign_config in self.signs_config:
            color_name = sign_config.get('color', '')
            if color_name not in self.color_ranges:
                continue

            color_range = self.color_ranges[color_name]
            mask = self._create_color_mask(hsv, color_range)

            # 形态学处理
            kernel = np.ones((5, 5), np.uint8)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)

            # 寻找轮廓
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

            best_circle = None
            best_score = 0

            for contour in contours:
                area = cv2.contourArea(contour)
                if area < self.min_circle_area:
                    continue

                peri = cv2.arcLength(contour, True)
                if peri == 0:
                    continue
                circularity = 4 * np.pi * area / (peri * peri)

                if circularity > self.circularity_threshold:
                    M = cv2.moments(contour)
                    if M['m00'] == 0:
                        continue
                    cx = int(M['m10'] / M['m00'])
                    cy = int(M['m01'] / M['m00'])

                    # 对绿色灯给予更高分数
                    score = circularity * area
                    if color_name == 'green':
                        score *= 1.1

                    if score > best_score:
                        best_score = score
                        best_circle = {
                            'color': color_name,
                            'center': (cx, cy),
                            'area': area,
                            'circularity': circularity,
                            'score': score
                        }

            if best_circle:
                intersection = self._determine_intersection(best_circle['center'], (width, height))
                return {
                    'timestamp': rospy.Time.now().to_sec(),
                    'sign': f"{best_circle['color']}_light",
                    'color': best_circle['color'],
                    'intersection': intersection,
                    'confidence': float(best_circle['circularity']),
                    'status': 'success' if best_circle['color'] == 'green' else 'blocked'
                }

        return None

    def _create_color_mask(self, hsv, color_range):
        """创建颜色掩膜，支持双区间（如红色跨越0度）"""
        if 'lower1' in color_range:
            mask1 = cv2.inRange(hsv,
                                np.array(color_range['lower1']),
                                np.array(color_range['upper1']))
            mask2 = cv2.inRange(hsv,
                                np.array(color_range['lower2']),
                                np.array(color_range['upper2']))
            return cv2.bitwise_or(mask1, mask2)
        else:
            return cv2.inRange(hsv,
                               np.array(color_range['lower']),
                               np.array(color_range['upper']))

    def _determine_intersection(self, center, image_shape):
        """根据灯在图像中的位置判断路口"""
        x, _ = center
        w = image_shape[0]
        if x < w / 3:
            return "1"   # 左侧路口
        elif x > 2 * w / 3:
            return "2"   # 右侧路口
        else:
            return "1"   # 默认路口1

    def visualize(self, image, result):
        """可视化检测结果"""
        if result:
            cx, cy = result.get('center', (0, 0))
            cv2.circle(image, (cx, cy), 20, (0, 255, 0), 2)
            text = f"{result['color']}: {result['confidence']:.2f}"
            cv2.putText(image, text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        cv2.imshow("Road Sign Detection", image)
        cv2.waitKey(1)

    def publish_result(self, result):
        msg = String()
        msg.data = json.dumps(result, ensure_ascii=False)
        self.result_pub.publish(msg)
        rospy.loginfo(f"路标识别: {result['sign']} ({result['color']}), 路口{result['intersection']}")

    def run(self):
        if self.debug:
            cv2.namedWindow("Road Sign Detection", cv2.WINDOW_NORMAL)
        rate = rospy.Rate(30)
        while not rospy.is_shutdown():
            rate.sleep()
        if self.debug:
            cv2.destroyAllWindows()


if __name__ == '__main__':
    try:
        detector = RoadSignDetector()
        detector.run()
    except rospy.ROSInterruptException:
        pass
