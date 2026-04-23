#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
路标识别节点
识别路标（红绿灯）状态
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
    """路标识别节点"""

    def __init__(self):
        rospy.init_node('road_sign_detector', anonymous=True)

        self.debug = rospy.get_param('~debug', False)

        # 加载路标识别参数
        self.enabled = rospy.get_param('~road_sign/enabled', True)
        template_path = rospy.get_param('~road_sign/template_path', '')
        self.match_threshold = rospy.get_param('~road_sign/match_threshold', 0.8)
        self.signs_config = rospy.get_param('~road_sign/signs', [])

        # 初始化
        self.bridge = CvBridge()
        self.templates = {}
        self.sign_colors = {}

        # 加载模板
        self.load_templates(template_path)

        # 发布者
        self.result_pub = rospy.Publisher('/vision/road_sign_result', String, queue_size=10)

        # 订阅者
        rospy.Subscriber('/usb_cam/image_raw', Image, self.image_callback)
        rospy.Subscriber('/vision/status', String, self.vision_status_callback)

        # 状态变量
        self.active = False
        self.detected_sign = None

        # 路口映射
        self.intersection_mapping = {
            "green_light": ["1", "2"],  # 绿灯对应的路口
            "red_light": []             # 红灯对应的路口
        }

        rospy.loginfo("路标识别节点已启动")

    def load_templates(self, template_path):
        """加载路标模板"""
        try:
            template_path = os.path.expanduser(template_path)

            if not os.path.exists(template_path):
                rospy.logwarn(f"模板路径不存在: {template_path}")
                self.create_default_templates()
                return

            # 加载配置的模板
            for sign_config in self.signs_config:
                name = sign_config.get('name', '')
                file = sign_config.get('file', '')
                color = sign_config.get('color', '')

                file_path = os.path.join(template_path, file)
                if os.path.exists(file_path):
                    template = cv2.imread(file_path, cv2.IMREAD_GRAYSCALE)
                    if template is not None:
                        self.templates[name] = template
                        self.sign_colors[name] = color
                        rospy.loginfo(f"加载模板: {name} ({file})")
                    else:
                        rospy.logwarn(f"无法读取模板文件: {file_path}")
                else:
                    rospy.logwarn(f"模板文件不存在: {file_path}")

            # 如果没有加载到模板，创建默认模板
            if not self.templates:
                self.create_default_templates()

        except Exception as e:
            rospy.logerr(f"模板加载失败: {e}")
            self.create_default_templates()

    def create_default_templates(self):
        """创建默认模板（红绿灯）"""
        rospy.loginfo("创建默认红绿灯模板")

        # 创建绿色圆形模板
        green_template = np.zeros((50, 50), dtype=np.uint8)
        cv2.circle(green_template, (25, 25), 20, 255, -1)
        self.templates['green_light'] = green_template
        self.sign_colors['green_light'] = 'green'

        # 创建红色圆形模板
        red_template = np.zeros((50, 50), dtype=np.uint8)
        cv2.circle(red_template, (25, 25), 20, 255, -1)
        self.templates['red_light'] = red_template
        self.sign_colors['red_light'] = 'red'

        # 创建黄色圆形模板
        yellow_template = np.zeros((50, 50), dtype=np.uint8)
        cv2.circle(yellow_template, (25, 25), 20, 255, -1)
        self.templates['yellow_light'] = yellow_template
        self.sign_colors['yellow_light'] = 'yellow'

    def vision_status_callback(self, msg):
        """视觉状态回调"""
        self.active = (msg.data == "road_sign")
        if self.active:
            rospy.loginfo("路标识别模式激活")
            self.detected_sign = None

    def image_callback(self, msg):
        """图像回调"""
        if not self.active or not self.enabled or not self.templates:
            return

        try:
            # 转换图像
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)

            # 图像预处理
            blurred = cv2.GaussianBlur(gray, (5, 5), 0)
            edges = cv2.Canny(blurred, 50, 150)

            best_match = None
            best_score = 0
            best_template = None

            # 对每个模板进行匹配
            for name, template in self.templates.items():
                # 模板匹配
                result = cv2.matchTemplate(edges, template, cv2.TM_CCOEFF_NORMED)
                min_val, max_val, min_loc, max_loc = cv2.minMaxLoc(result)

                if max_val > self.match_threshold and max_val > best_score:
                    best_score = max_val
                    best_match = {
                        'name': name,
                        'score': max_val,
                        'location': max_loc,
                        'template_size': template.shape[::-1]
                    }
                    best_template = template

            # 处理最佳匹配
            if best_match and best_score > self.match_threshold:
                self.process_detection(best_match, cv_image, best_template)

            # 可视化
            if self.debug:
                self.visualize_detection(cv_image, best_match)

        except Exception as e:
            rospy.logerr(f"路标识别错误: {e}")

    def process_detection(self, match, image, template):
        """处理检测结果"""
        name = match['name']
        score = match['score']
        location = match['location']
        template_size = match['template_size']

        # 获取颜色
        color = self.sign_colors.get(name, 'unknown')

        # 确定路口
        intersection = self.determine_intersection(name, location, image.shape)

        # 构建结果
        result = {
            'timestamp': rospy.Time.now().to_sec(),
            'sign': name,
            'color': color,
            'intersection': intersection,
            'confidence': float(score),
            'status': 'success' if color == 'green' else 'blocked'
        }

        # 只发布绿灯结果
        if color == 'green':
            self.detected_sign = result
            self.publish_result(result)
            self.active = False  # 识别到绿灯后停止识别

    def determine_intersection(self, sign_name, location, image_shape):
        """根据位置确定路口"""
        height, width = image_shape[:2]
        x, y = location

        # 根据位置判断路口
        if x < width / 2:
            return "1"  # 左侧路口
        else:
            return "2"  # 右侧路口

    def visualize_detection(self, image, match):
        """可视化检测结果"""
        if match:
            name = match['name']
            score = match['score']
            location = match['location']
            template_size = match['template_size']

            # 绘制匹配区域
            top_left = location
            bottom_right = (top_left[0] + template_size[0], top_left[1] + template_size[1])
            cv2.rectangle(image, top_left, bottom_right, (0, 255, 0), 2)

            # 绘制标签
            text = f"{name}: {score:.2f}"
            cv2.putText(image, text, (top_left[0], top_left[1] - 10),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

        # 显示图像
        cv2.imshow("Road Sign Detection", image)
        cv2.waitKey(1)

    def publish_result(self, result):
        """发布识别结果"""
        msg = String()
        msg.data = json.dumps(result, ensure_ascii=False)
        self.result_pub.publish(msg)

        rospy.loginfo(f"路标识别结果: {result['sign']} ({result['color']}), 路口: {result['intersection']}")

    def run(self):
        """主循环"""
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
