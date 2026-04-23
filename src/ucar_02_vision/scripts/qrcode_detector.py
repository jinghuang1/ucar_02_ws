#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
二维码识别节点
识别任务领取区的二维码
"""

import rospy
from std_msgs.msg import String
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np
import json
import time


class QRCodeDetector:
    """二维码识别节点"""

    def __init__(self):
        rospy.init_node('qrcode_detector', anonymous=True)

        self.debug = rospy.get_param('~debug', False)

        # 加载二维码识别参数
        self.enabled = rospy.get_param('~qrcode/enabled', True)
        self.detection_area = rospy.get_param('~qrcode/detection_area', [0.2, 0.2, 0.8, 0.8])
        self.min_size = rospy.get_param('~qrcode/min_size', 50)
        self.timeout = rospy.get_param('~qrcode/timeout', 5.0)

        # 初始化
        self.bridge = CvBridge()
        self.qr_detector = cv2.QRCodeDetector()

        # 发布者
        self.result_pub = rospy.Publisher('/vision/qrcode_result', String, queue_size=10)

        # 订阅者
        rospy.Subscriber('/usb_cam/image_raw', Image, self.image_callback)
        rospy.Subscriber('/vision/status', String, self.vision_status_callback)

        # 状态变量
        self.active = False
        self.last_detection_time = 0
        self.detected_data = None

        # 物品映射表
        self.item_mapping = {
            "fruit": ["apple", "banana", "orange"],
            "vegetable": ["tomato", "cucumber", "carrot"],
            "drink": ["water", "juice", "cola"],
            "dessert": ["cake", "cookie", "icecream"]
        }

        rospy.loginfo("二维码识别节点已启动")

    def vision_status_callback(self, msg):
        """视觉状态回调"""
        self.active = (msg.data == "qrcode")
        if self.active:
            rospy.loginfo("二维码识别模式激活")
            self.detected_data = None
            self.last_detection_time = time.time()

    def image_callback(self, msg):
        """图像回调"""
        if not self.active or not self.enabled:
            return

        try:
            # 转换图像
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            height, width = cv_image.shape[:2]

            # 设置检测区域
            x1 = int(width * self.detection_area[0])
            y1 = int(height * self.detection_area[1])
            x2 = int(width * self.detection_area[2])
            y2 = int(height * self.detection_area[3])

            roi = cv_image[y1:y2, x1:x2]

            # 检测二维码
            data, bbox, _ = self.qr_detector.detectAndDecode(roi)

            if data and len(data) > 0:
                # 检查二维码尺寸
                if bbox is not None:
                    bbox = bbox.astype(int)
                    size = np.linalg.norm(bbox[0] - bbox[1])
                    if size >= self.min_size:
                        self.process_qrcode_data(data)
                        self.visualize_detection(cv_image, bbox, data, x1, y1)

            # 检查超时
            if time.time() - self.last_detection_time > self.timeout:
                rospy.logwarn("二维码识别超时")
                self.active = False

        except Exception as e:
            rospy.logerr(f"二维码识别错误: {e}")

    def process_qrcode_data(self, data):
        """处理二维码数据"""
        rospy.loginfo(f"检测到二维码: {data}")

        # 解析任务数据
        task_items = []
        try:
            # 假设二维码内容为物品类别，如 "fruit,vegetable"
            categories = data.split(',')
            for category in categories:
                category = category.strip().lower()
                if category in self.item_mapping:
                    # 随机选择该类别的物品
                    import random
                    item = random.choice(self.item_mapping[category])
                    task_items.append(item)
                else:
                    rospy.logwarn(f"未知的物品类别: {category}")
        except Exception as e:
            rospy.logerr(f"二维码数据解析失败: {e}")
            return

        if task_items:
            # 构建结果消息
            result = {
                'timestamp': rospy.Time.now().to_sec(),
                'data': data,
                'items': task_items,
                'status': 'success'
            }

            self.detected_data = result
            self.publish_result(result)
            self.active = False

    def visualize_detection(self, image, bbox, data, offset_x, offset_y):
        """可视化检测结果"""
        if self.debug:
            # 绘制检测区域
            height, width = image.shape[:2]
            x1 = int(width * self.detection_area[0])
            y1 = int(height * self.detection_area[1])
            x2 = int(width * self.detection_area[2])
            y2 = int(height * self.detection_area[3])
            cv2.rectangle(image, (x1, y1), (x2, y2), (0, 255, 0), 2)

            # 绘制二维码边界框
            for i in range(len(bbox)):
                pt1 = tuple((bbox[i][0] + offset_x, bbox[i][1] + offset_y))
                pt2 = tuple((bbox[(i + 1) % len(bbox)][0] + offset_x, bbox[(i + 1) % len(bbox)][1] + offset_y))
                cv2.line(image, pt1, pt2, (255, 0, 0), 3)

            # 显示二维码内容
            cv2.putText(image, f"QR: {data}", (10, 30),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)

            # 显示图像
            cv2.imshow("QR Code Detection", image)
            cv2.waitKey(1)

    def publish_result(self, result):
        """发布识别结果"""
        msg = String()
        msg.data = json.dumps(result, ensure_ascii=False)
        self.result_pub.publish(msg)
        rospy.loginfo(f"发布二维码结果: {result}")

    def run(self):
        """主循环"""
        if self.debug:
            cv2.namedWindow("QR Code Detection", cv2.WINDOW_NORMAL)

        rate = rospy.Rate(30)
        while not rospy.is_shutdown():
            rate.sleep()

        if self.debug:
            cv2.destroyAllWindows()


if __name__ == '__main__':
    try:
        detector = QRCodeDetector()
        detector.run()
    except rospy.ROSInterruptException:
        pass
