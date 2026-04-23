#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
语音管理节点
协调ASR语音识别和TTS语音合成
"""
import rospy
from std_msgs.msg import String, Bool
import json


class VoiceManager:
    def __init__(self):
        rospy.init_node('voice_manager', anonymous=True)

        # 状态
        self.is_listening = False
        self.last_text = ""

        # 发布者
        self.command_pub = rospy.Publisher('/voice/command', String, queue_size=10)
        self.speak_pub = rospy.Publisher('/voice/speak', String, queue_size=10)

        # 订阅者
        rospy.Subscriber('/voice/text', String, self.text_callback)
        rospy.Subscriber('/voice/intent', String, self.intent_callback)
        rospy.Subscriber('/voice/wakeup', Bool, self.wakeup_callback)

        rospy.loginfo("语音管理节点已启动")

    def text_callback(self, msg):
        self.last_text = msg.data
        rospy.loginfo(f"语音输入: {msg.data}")

    def intent_callback(self, msg):
        try:
            intent = json.loads(msg.data)
            command = intent.get('action', '')
            if command:
                cmd_msg = String()
                cmd_msg.data = json.dumps({'action': command, 'text': intent.get('text', '')})
                self.command_pub.publish(cmd_msg)
                rospy.loginfo(f"发布语音命令: {command}")
        except json.JSONDecodeError:
            rospy.logwarn("意图解析失败")

    def wakeup_callback(self, msg):
        if msg.data:
            rospy.loginfo("已唤醒，等待语音指令")
            self.speak("我在，请说指令")

    def speak(self, text):
        msg = String()
        msg.data = text
        self.speak_pub.publish(msg)

    def run(self):
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            rate.sleep()


if __name__ == '__main__':
    try:
        node = VoiceManager()
        node.run()
    except rospy.ROSInterruptException:
        pass
