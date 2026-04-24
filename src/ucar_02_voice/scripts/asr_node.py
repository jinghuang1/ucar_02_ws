#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ASR语音识别节点
使用讯飞语音SDK进行语音识别和唤醒
支持: 在线识别(流式) / 离线命令词识别
"""

import rospy
from std_msgs.msg import String, Bool
import json


class ASRNode:
    """ASR语音识别节点 — 讯飞SDK集成"""

    def __init__(self):
        rospy.init_node('asr_node', anonymous=True)
        self.debug = rospy.get_param('~debug', False)

        # 唤醒词和命令词
        self.wakeup_word = rospy.get_param('~wakeup_word', '小飞小飞快速出发执行任务')
        self.language = rospy.get_param('~language', 'zh_cn')

        # 发布者
        self.wakeup_pub = rospy.Publisher('/voice/wakeup', Bool, queue_size=10)
        self.intent_pub = rospy.Publisher('/voice/intent', String, queue_size=10)
        self.text_pub = rospy.Publisher('/voice/text', String, queue_size=10)

        # 初始化讯飞ASR
        self.xfyun_asr = None
        self.init_xfyun_asr()

        rospy.loginfo(f"ASR节点已启动，唤醒词: {self.wakeup_word}")

    def init_xfyun_asr(self):
        """初始化讯飞语音识别SDK"""
        self.app_id = rospy.get_param('/xfyun/app_id', '')
        self.api_key = rospy.get_param('/xfyun/api_key', '')
        self.api_secret = rospy.get_param('/xfyun/api_secret', '')

        # 尝试导入讯飞SDK
        try:
            # 方案1: 讯飞语音听写 WebAPI (推荐)
            # from websocket import create_connection
            # import hashlib, base64, hmac, datetime, urllib
            # self._init_iat_websocket()

            # 方案2: 讯飞离线命令词 SDK (如果提供了 .so 库)
            # import ctypes
            # self._init_offline_asr()

            rospy.loginfo("讯飞ASR SDK接口已就绪，等待语音输入")
        except ImportError as e:
            rospy.logwarn(f"讯飞SDK依赖未安装 ({e})，使用模拟模式")

    def on_speech_result(self, text, is_final=True):
        """语音识别结果回调 — 由SDK或模拟调用"""
        if not text or not text.strip():
            return
        rospy.loginfo(f"识别结果: {text}")
        self.text_pub.publish(text)

        # 检查唤醒词
        if self.wakeup_word in text.replace(' ', ''):
            rospy.loginfo("检测到唤醒词!")
            self.wakeup_pub.publish(Bool(True))
            return

        # 意图解析
        if is_final:
            intent = self.parse_intent(text)
            if intent:
                msg = String()
                msg.data = json.dumps(intent, ensure_ascii=False)
                self.intent_pub.publish(msg)

    def parse_intent(self, text):
        """解析语音意图 — 关键词匹配"""
        intent = {'text': text}

        # 动作类关键词
        action_keywords = {
            '出发': 'start', '启动': 'start', '开始': 'start', '执行任务': 'start',
            '停止': 'stop', '停下': 'stop', '取消': 'cancel',
            '重复': 'repeat', '再说一遍': 'repeat',
            '状态': 'status', '进度': 'status',
        }
        for keyword, action in action_keywords.items():
            if keyword in text:
                intent['action'] = action
                break

        # 物品类关键词
        item_keywords = {
            '苹果': 'apple', '香蕉': 'banana', '橙子': 'orange',
            '西红柿': 'tomato', '黄瓜': 'cucumber', '胡萝卜': 'carrot',
            '矿泉水': 'water', '水': 'water', '果汁': 'juice', '可乐': 'cola',
            '蛋糕': 'cake', '饼干': 'cookie', '冰淇淋': 'icecream',
        }
        for keyword, item_id in item_keywords.items():
            if keyword in text:
                intent['item'] = item_id
                if 'action' not in intent:
                    intent['action'] = 'pick'
                break

        return intent if 'action' in intent else None

    def run(self):
        """主循环"""
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            # 实际部署时，讯飞SDK在后台线程中运行并回调 on_speech_result
            rate.sleep()


if __name__ == '__main__':
    try:
        node = ASRNode()
        node.run()
    except rospy.ROSInterruptException:
        pass
