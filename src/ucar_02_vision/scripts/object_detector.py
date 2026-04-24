#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
物体识别节点
识别拣货区物品 — 基于颜色特征+轮廓分析的HSV识别作为主要方法
DNN模型作为辅助（用于验证）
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
    """物体识别节点 — HSV颜色特征+轮廓分析"""

    def __init__(self):
        rospy.init_node('object_detector', anonymous=True)
        self.debug = rospy.get_param('~debug', False)
        self.enabled = rospy.get_param('~object/enabled', True)
        self.confidence_threshold = rospy.get_param('~object/confidence_threshold', 0.5)
        model_path = rospy.get_param('~object/model_path', '')
        label_path = rospy.get_param('~object/label_path', '')
        self.detection_classes = rospy.get_param('~object/detection_classes', [])

        self.bridge = CvBridge()
        self.net = None
        self.classes = []

        # HSV颜色特征表 — 比赛物品的颜色特征
        self.item_color_features = {
            "apple":    {"ranges": [{"lower": [0, 50, 50], "upper": [10, 255, 255]},   # 红色
                                    {"lower": [170, 50, 50], "upper": [179, 255, 255]}],
                         "area_range": [500, 10000], "shape": "round"},
            "banana":   {"ranges": [{"lower": [20, 50, 50], "upper": [35, 255, 255]}],  # 黄色
                         "area_range": [300, 8000], "shape": "elongated"},
            "orange":   {"ranges": [{"lower": [5, 80, 80], "upper": [20, 255, 255]}],   # 橙色
                         "area_range": [400, 8000], "shape": "round"},
            "tomato":   {"ranges": [{"lower": [0, 80, 50], "upper": [10, 255, 255]},
                                    {"lower": [170, 80, 50], "upper": [179, 255, 255]}],
                         "area_range": [400, 9000], "shape": "round"},
            "cucumber": {"ranges": [{"lower": [30, 40, 40], "upper": [80, 255, 200]}],  # 绿色
                         "area_range": [300, 8000], "shape": "elongated"},
            "carrot":   {"ranges": [{"lower": [5, 80, 80], "upper": [20, 255, 200]}],   # 橙色
                         "area_range": [300, 7000], "shape": "elongated"},
            "water":    {"ranges": [{"lower": [0, 0, 150], "upper": [180, 30, 255]}],    # 透明/白色
                         "area_range": [500, 10000], "shape": "rect"},
            "juice":    {"ranges": [{"lower": [10, 80, 80], "upper": [25, 255, 200]}],   # 橙色
                         "area_range": [400, 9000], "shape": "rect"},
            "cola":     {"ranges": [{"lower": [0, 0, 0], "upper": [180, 50, 80]}],       # 深色
                         "area_range": [400, 9000], "shape": "rect"},
            "cake":     {"ranges": [{"lower": [20, 30, 80], "upper": [40, 200, 255]}],   # 黄色
                         "area_range": [600, 12000], "shape": "rect"},
            "cookie":   {"ranges": [{"lower": [10, 50, 80], "upper": [30, 200, 200]}],   # 棕色
                         "area_range": [200, 5000], "shape": "round"},
            "icecream": {"ranges": [{"lower": [0, 0, 150], "upper": [180, 40, 255]}],    # 白色
                         "area_range": [400, 8000], "shape": "triangle"},
        }

        # 物品价格表 (元)
        self.price_table = {
            "apple": 3.5, "banana": 4.0, "orange": 3.0,
            "tomato": 2.5, "cucumber": 2.0, "carrot": 1.5,
            "water": 1.5, "juice": 3.0, "cola": 2.5,
            "cake": 5.0, "cookie": 4.0, "icecream": 4.5
        }

        self.load_model(model_path, label_path)

        self.result_pub = rospy.Publisher('/vision/object_result', String, queue_size=10)

        rospy.Subscriber('/usb_cam/image_raw', Image, self.image_callback)
        rospy.Subscriber('/vision/status', String, self.vision_status_callback)

        self.active = False
        self.detected_items = []
        rospy.loginfo("物体识别节点已启动 (HSV颜色特征+轮廓分析)")

    def load_model(self, model_path, label_path):
        """加载深度学习模型（作为辅助）"""
        try:
            if label_path:
                label_path = os.path.expanduser(label_path)
            if label_path and os.path.exists(label_path):
                with open(label_path, 'r') as f:
                    self.classes = [line.strip() for line in f.readlines()]
                rospy.loginfo(f"加载了 {len(self.classes)} 个类别")
            else:
                self.classes = self.detection_classes

            if model_path:
                model_path_full = os.path.expanduser(model_path)
            if model_path and os.path.exists(model_path_full):
                # 尝试加载Caffe模型
                prototxt = model_path_full.replace('.caffemodel', '.prototxt')
                if os.path.exists(prototxt):
                    self.net = cv2.dnn.readNetFromCaffe(prototxt, model_path_full)
                    rospy.loginfo(f"DNN模型加载成功: {model_path_full}")
        except Exception as e:
            rospy.logwarn(f"DNN模型加载失败: {e}，使用纯HSV方法")

    def vision_status_callback(self, msg):
        self.active = (msg.data == "object")
        if self.active:
            rospy.loginfo("物体识别模式激活")
            self.detected_items = []

    def image_callback(self, msg):
        if not self.active or not self.enabled:
            return
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")

            # 先用HSV颜色特征方法检测
            results = self.detect_by_hsv(cv_image)

            # 如果DNN模型可用，也尝试DNN检测作为辅助
            if self.net is not None and self.classes:
                dnn_results = self.detect_by_dnn(cv_image)
                results.extend(dnn_results)

            # 去重并发布
            seen = set()
            for r in results:
                item = r['item']
                if item not in seen:
                    seen.add(item)
                    self.publish_result(r)
                    if item not in self.detected_items:
                        self.detected_items.append(item)

            if self.debug and results:
                self.visualize(cv_image, results)

        except Exception as e:
            rospy.logerr(f"物体识别错误: {e}")

    def detect_by_hsv(self, image):
        """基于HSV颜色特征的物品检测"""
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        results = []

        for item_name, features in self.item_color_features.items():
            if self.detection_classes and item_name not in self.detection_classes:
                continue

            combined_mask = None
            for range_def in features['ranges']:
                mask = cv2.inRange(hsv,
                                   np.array(range_def['lower']),
                                   np.array(range_def['upper']))
                if combined_mask is None:
                    combined_mask = mask
                else:
                    combined_mask = cv2.bitwise_or(combined_mask, mask)

            if combined_mask is None:
                continue

            # 形态学处理
            kernel = np.ones((3, 3), np.uint8)
            combined_mask = cv2.morphologyEx(combined_mask, cv2.MORPH_OPEN, kernel)
            combined_mask = cv2.morphologyEx(combined_mask, cv2.MORPH_CLOSE, kernel)

            contours, _ = cv2.findContours(combined_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

            for contour in contours:
                area = cv2.contourArea(contour)
                min_area, max_area = features['area_range']
                if area < min_area or area > max_area:
                    continue

                # 形状分析
                shape_match = self._check_shape(contour, features.get('shape', ''))

                if shape_match:
                    x, y, w, h = cv2.boundingRect(contour)
                    price = self.price_table.get(item_name, 0.0)

                    results.append({
                        'timestamp': rospy.Time.now().to_sec(),
                        'item': item_name,
                        'price': price,
                        'confidence': 0.75,  # HSV方法的基础置信度
                        'bbox': [int(x), int(y), int(x + w), int(y + h)],
                        'method': 'hsv',
                        'status': 'success'
                    })

        return results

    def _check_shape(self, contour, expected_shape):
        """检查轮廓形状是否匹配预期"""
        if not expected_shape:
            return True
        area = cv2.contourArea(contour)
        if area == 0:
            return False
        peri = cv2.arcLength(contour, True)
        circularity = 4 * np.pi * area / (peri * peri) if peri > 0 else 0

        x, y, w, h = cv2.boundingRect(contour)
        aspect_ratio = float(w) / h if h > 0 else 0

        if expected_shape == "round":
            return circularity > 0.5
        elif expected_shape == "elongated":
            return (aspect_ratio > 1.5 or aspect_ratio < 0.67)
        elif expected_shape == "rect":
            return 0.7 < aspect_ratio < 1.4 and circularity < 0.8
        elif expected_shape == "triangle":
            return circularity < 0.7 and 0.5 < aspect_ratio < 2.0
        return True

    def detect_by_dnn(self, image):
        """基于DNN的辅助检测"""
        results = []
        try:
            height, width = image.shape[:2]
            blob = cv2.dnn.blobFromImage(image, 0.007843, (300, 300), 127.5)
            self.net.setInput(blob)
            detections = self.net.forward()

            for i in range(detections.shape[2]):
                confidence = detections[0, 0, i, 2]
                if confidence > self.confidence_threshold:
                    class_id = int(detections[0, 0, i, 1])
                    if class_id < len(self.classes):
                        label = self.classes[class_id]
                        if label in self.detection_classes:
                            box = detections[0, 0, i, 3:7] * np.array([width, height, width, height])
                            (sx, sy, ex, ey) = box.astype("int")
                            price = self.price_table.get(label, 0.0)
                            results.append({
                                'timestamp': rospy.Time.now().to_sec(),
                                'item': label,
                                'price': price,
                                'confidence': float(confidence),
                                'bbox': [int(sx), int(sy), int(ex), int(ey)],
                                'method': 'dnn',
                                'status': 'success'
                            })
        except Exception as e:
            rospy.logwarn(f"DNN检测失败: {e}")
        return results

    def visualize(self, image, results):
        for r in results:
            bbox = r['bbox']
            cv2.rectangle(image, (bbox[0], bbox[1]), (bbox[2], bbox[3]), (0, 255, 0), 2)
            text = f"{r['item']} {r['price']}¥"
            y = max(bbox[1] - 10, 20)
            cv2.putText(image, text, (bbox[0], y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
        cv2.imshow("Object Detection", image)
        cv2.waitKey(1)

    def publish_result(self, result):
        msg = String()
        msg.data = json.dumps(result, ensure_ascii=False)
        self.result_pub.publish(msg)
        if self.debug:
            rospy.loginfo(f"检测到: {result['item']}, 价格: {result['price']}¥")

    def run(self):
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
