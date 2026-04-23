#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
物体识别节点
识别拣货区的物品
"""

import rospy
from std_msgs.msg import String
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np
import json
import os


class ObjectDetector:
    """物体识别节点"""

    def __init__(self):
        rospy.init_node('object_detector', anonymous=True)

        self.debug = rospy.get_param('~debug', False)

        # 加载物体识别参数
        self.enabled = rospy.get_param('~object/enabled', True)
        model_path = rospy.get_param('~object/model_path', '')
        label_path = rospy.get_param('~object/label_path', '')
        self.confidence_threshold = rospy.get_param('~object/confidence_threshold', 0.6)
        self.detection_classes = rospy.get_param('~object/detection_classes', [])

        # 初始化
        self.bridge = CvBridge()
        self.net = None
        self.classes = []
        self.colors = []

        # 加载模型
        self.load_model(model_path, label_path)

        # 物品价格表
        self.price_table = {
            "apple": 3.5, "banana": 4.0, "orange": 3.0,
            "tomato": 2.5, "cucumber": 2.0, "carrot": 1.5,
            "water": 1.5, "juice": 3.0, "cola": 2.5,
            "cake": 5.0, "cookie": 4.0, "icecream": 4.5
        }

        # 发布者
        self.result_pub = rospy.Publisher('/vision/object_result', String, queue_size=10)

        # 订阅者
        rospy.Subscriber('/usb_cam/image_raw', Image, self.image_callback)
        rospy.Subscriber('/vision/status', String, self.vision_status_callback)

        # 状态变量
        self.active = False
        self.detected_items = []

        rospy.loginfo("物体识别节点已启动")

    def load_model(self, model_path, label_path):
        """加载深度学习模型"""
        try:
            # 扩展路径变量
            model_path = os.path.expanduser(model_path)
            label_path = os.path.expanduser(label_path)

            # 加载类别标签
            if os.path.exists(label_path):
                with open(label_path, 'r') as f:
                    self.classes = [line.strip() for line in f.readlines()]
                rospy.loginfo(f"加载了 {len(self.classes)} 个类别")
            else:
                rospy.logwarn(f"标签文件不存在: {label_path}")
                self.classes = self.detection_classes

            # 加载模型
            if os.path.exists(model_path):
                self.net = cv2.dnn.readNet(model_path)
                rospy.loginfo(f"模型加载成功: {model_path}")
            else:
                rospy.logwarn(f"模型文件不存在: {model_path}")
                # 使用默认的MobileNet SSD
                self.load_default_model()

            # 生成随机颜色
            np.random.seed(42)
            self.colors = np.random.uniform(0, 255, size=(len(self.classes), 3))

        except Exception as e:
            rospy.logerr(f"模型加载失败: {e}")
            self.load_default_model()

    def load_default_model(self):
        """加载默认模型"""
        try:
            # 使用OpenCV的MobileNet SSD
            model_path = "MobileNetSSD_deploy.caffemodel"
            config_path = "MobileNetSSD_deploy.prototxt"

            # 尝试从OpenCV示例中加载
            self.net = cv2.dnn.readNetFromCaffe(config_path, model_path)
            self.classes = ["background", "aeroplane", "bicycle", "bird", "boat",
                           "bottle", "bus", "car", "cat", "chair", "cow", "diningtable",
                           "dog", "horse", "motorbike", "person", "pottedplant",
                           "sheep", "sofa", "train", "tvmonitor"]
            rospy.loginfo("使用默认MobileNet SSD模型")

        except Exception as e:
            rospy.logerr(f"默认模型加载失败: {e}")
            self.net = None

    def vision_status_callback(self, msg):
        """视觉状态回调"""
        self.active = (msg.data == "object")
        if self.active:
            rospy.loginfo("物体识别模式激活")
            self.detected_items = []

    def image_callback(self, msg):
        """图像回调"""
        if not self.active or not self.enabled or self.net is None:
            return

        try:
            # 转换图像
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            height, width = cv_image.shape[:2]

            # 预处理图像
            blob = cv2.dnn.blobFromImage(cv_image, 0.007843, (300, 300), 127.5)
            self.net.setInput(blob)

            # 执行检测
            detections = self.net.forward()

            # 处理检测结果
            for i in range(detections.shape[2]):
                confidence = detections[0, 0, i, 2]

                if confidence > self.confidence_threshold:
                    class_id = int(detections[0, 0, i, 1])

                    if class_id < len(self.classes):
                        label = self.classes[class_id]

                        # 检查是否是需要检测的物品
                        if label in self.detection_classes:
                            # 计算边界框
                            box = detections[0, 0, i, 3:7] * np.array([width, height, width, height])
                            (startX, startY, endX, endY) = box.astype("int")

                            # 获取价格
                            price = self.price_table.get(label, 0.0)

                            # 构建结果
                            result = {
                                'timestamp': rospy.Time.now().to_sec(),
                                'item': label,
                                'price': price,
                                'confidence': float(confidence),
                                'bbox': [int(startX), int(startY), int(endX), int(endY)],
                                'status': 'success'
                            }

                            # 发布结果
                            self.publish_result(result)

                            # 添加到已检测列表
                            if label not in self.detected_items:
                                self.detected_items.append(label)

                            # 可视化
                            if self.debug:
                                self.visualize_detection(cv_image, label, confidence, startX, startY, endX, endY)

        except Exception as e:
            rospy.logerr(f"物体识别错误: {e}")

    def visualize_detection(self, image, label, confidence, startX, startY, endX, endY):
        """可视化检测结果"""
        # 绘制边界框
        color = self.colors[self.classes.index(label) % len(self.colors)] if label in self.classes else (0, 255, 0)
        cv2.rectangle(image, (startX, startY), (endX, endY), color, 2)

        # 绘制标签
        text = f"{label}: {confidence:.2f}"
        y = startY - 10 if startY - 10 > 10 else startY + 10
        cv2.putText(image, text, (startX, y),
                   cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)

        # 显示图像
        cv2.imshow("Object Detection", image)
        cv2.waitKey(1)

    def publish_result(self, result):
        """发布识别结果"""
        msg = String()
        msg.data = json.dumps(result, ensure_ascii=False)
        self.result_pub.publish(msg)

        if self.debug:
            rospy.loginfo(f"检测到物品: {result['item']}, 价格: {result['price']}, 置信度: {result['confidence']:.2f}")

    def run(self):
        """主循环"""
        if self.debug:
            cv2.namedWindow("Object Detection", cv2.WINDOW_NORMAL)

        rate = rospy.Rate(30)
        while not rospy.is_shutdown():
            rate.sleep()

        if self.debug:
            cv2.destroyAllWindows()


if __name__ == '__main__':
    try:
        detector = ObjectDetector()
        detector.run()
    except rospy.ROSInterruptException:
        pass
