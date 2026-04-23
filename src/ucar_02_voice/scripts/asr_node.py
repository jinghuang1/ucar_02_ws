#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ASR语音识别节点
使用讯飞语音SDK进行语音识别和唤醒
"""

import rospy
from std_msgs.msg import String, Bool
import json


class ASRNode:
    """ASR语音识别节点"""

    def __init__(self):
        rospy.init_node('asr_node', anonymous=True)

        self.debug = rospy.get_param('~debug', False)

        # 唤醒词
        self.wakeup_word = rospy.get_param('~wakeup_word', '小飞小飞')

        # 发布者
        self.wakeup_pub = rospy.Publisher('/voice/wakeup', Bool, queue_size=10)
        self.intent_pub = rospy.Publisher('/voice/intent', String, queue_size=10)
        self.text_pub = rospy.Publisher('/voice/text', String, queue_size=10)

        # 初始化讯飞ASR
        self.init_xfyun_asr()

        rospy.loginfo(f"ASR节点已启动，唤醒词: {self.wakeup_word}")

    def init_xfyun_asr(self):
        """初始化讯飞语音识别SDK"""
        # TODO: 添加讯飞SDK初始化代码
        self.app_id = rospy.get_param('/xfyun/app_id', '')
        self.api_key = rospy.get_param('/xfyun/api_key', '')
        self.api_secret = rospy.get_param('/xfyun/api_secret', '')

        if self.debug:
            rospy.loginfo(f"ASR初始化: APPID={self.app_id}")

    def on_speech_result(self, text, is_final):
        """语音识别结果回调"""
        rospy.loginfo(f"识别结果: {text}")

        # 发布识别文本
        self.text_pub.publish(text)

        # 检查唤醒词
        if self.wakeup_word in text:
            rospy.loginfo("检测到唤醒词!")
            self.wakeup_pub.publish(Bool(True))
            return

        # 意图解析
        intent = self.parse_intent(text)
        if intent:
            msg = String()
            msg.data = json.dumps(intent, ensure_ascii=False)
            self.intent_pub.publish(msg)

    def parse_intent(self, text):
        """解析语音意图"""
        # TODO: 实现更复杂的意图解析
        intent = {'text': text}

        # 关键词匹配
        keywords = {
            '出发': 'start',
            '停止': 'stop',
            '取消': 'cancel',
            '水果': 'fruit',
            '蔬菜': 'vegetable',
            '饮料': 'drink',
        }

        for keyword, action in keywords.items():
            if keyword in text:
                intent['action'] = action
                break

        return intent if 'action' in intent else None

    def run(self):
        """主循环"""
        # TODO: 启动讯飞ASR监听
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            rate.sleep()


if __name__ == '__main__':
    try:
        node = ASRNode()
        node.run()
    except rospy.ROSInterruptException:
        pass
