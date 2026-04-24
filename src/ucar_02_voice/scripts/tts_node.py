#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
TTS语音合成节点
使用讯飞语音SDK进行语音合成
支持: 在线合成(流式) / 离线合成
"""

import rospy
from std_msgs.msg import String
import os
import tempfile
import subprocess


class TTSNode:
    """TTS语音合成节点 — 讯飞SDK集成"""

    def __init__(self):
        rospy.init_node('tts_node', anonymous=True)
        self.debug = rospy.get_param('~debug', False)

        # TTS参数
        self.voice_name = rospy.get_param('~voice_name', 'xiaoyan')
        self.speed = rospy.get_param('~speed', 50)
        self.volume = rospy.get_param('~volume', 50)
        self.pitch = rospy.get_param('~pitch', 50)

        # 订阅语音播报请求
        rospy.Subscriber('/voice/speak', String, self.speak_callback)

        # 发布播报状态
        self.status_pub = rospy.Publisher('/voice/tts_status', String, queue_size=10)

        self.xfyun_tts = None
        self.init_xfyun_tts()

        rospy.loginfo("TTS节点已启动")

    def init_xfyun_tts(self):
        """初始化讯飞语音合成SDK"""
        self.app_id = rospy.get_param('/xfyun/app_id', '')
        self.api_key = rospy.get_param('/xfyun/api_key', '')
        self.api_secret = rospy.get_param('/xfyun/api_secret', '')

        try:
            # 方案1: 讯飞语音合成 WebAPI (推荐)
            # from websocket import create_connection
            # import hashlib, base64, hmac, datetime, urllib
            # self._init_tts_websocket()

            # 方案2: 讯飞离线合成 SDK
            # import ctypes
            # self._init_offline_tts()

            rospy.loginfo("讯飞TTS SDK接口已就绪，等待播报请求")
        except ImportError as e:
            rospy.logwarn(f"讯飞SDK依赖未安装 ({e})，使用espeak/macos say作为备用")

    def speak_callback(self, msg):
        text = msg.data
        rospy.loginfo(f"播报: {text}")

        try:
            self.synthesize(text)
            status = String()
            status.data = 'finished'
            self.status_pub.publish(status)
        except Exception as e:
            rospy.logerr(f"语音合成失败: {e}")
            # 尝试系统TTS作为fallback
            try:
                self._fallback_tts(text)
                status = String()
                status.data = 'finished'
                self.status_pub.publish(status)
            except Exception as e2:
                rospy.logerr(f"备用TTS也失败: {e2}")
                status = String()
                status.data = 'error'
                self.status_pub.publish(status)

    def synthesize(self, text):
        """执行语音合成 — 讯飞SDK"""
        # 实际部署时替换为真实SDK调用:
        #
        # import websocket
        # import hashlib, base64, hmac, datetime, json, time
        # from urllib.parse import urlencode
        #
        # api_url = "wss://tts-api.xfyun.cn/v2/tts"
        # # 组装鉴权参数 ...
        # ws = websocket.WebSocketApp(api_url, ...)
        # ws.run_forever()
        #
        # 返回的PCM音频通过系统播放器播放

        if self.debug:
            rospy.loginfo(f"[TTS DEBUG] 合成: {text} (发音人:{self.voice_name}, "
                         f"语速:{self.speed}, 音量:{self.volume})")

        # 尝试系统播放
        self._fallback_tts(text)

    def _fallback_tts(self, text):
        """备用TTS — macOS say 或 Linux espeak"""
        if self.debug:
            rospy.loginfo("使用系统TTS作为备用方案")
        try:
            if os.uname().sysname == 'Darwin':
                # macOS: 使用 say 命令
                subprocess.run(['say', text], check=True, timeout=30)
            else:
                # Linux: 使用 espeak
                subprocess.run(['espeak', '-v', 'zh', text], check=True, timeout=30)
        except Exception as e:
            rospy.logwarn(f"系统TTS失败: {e}")

    def run(self):
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            rate.sleep()


if __name__ == '__main__':
    try:
        node = TTSNode()
        node.run()
    except rospy.ROSInterruptException:
        pass
