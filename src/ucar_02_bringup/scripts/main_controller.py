#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
U-CAR-02 主控制器
负责协调各模块完成比赛任务
"""

import rospy
import std_msgs.msg
from geometry_msgs.msg import Twist
from std_msgs.msg import String, Bool
from nav_msgs.msg import Odometry
import json
from enum import Enum


class TaskState(Enum):
    """任务状态枚举"""
    IDLE = 0                    # 空闲状态
    WAKE_UP = 1                 # 语音唤醒
    TASK_RECEIVE = 2            # 任务领取
    PICKING_REAL = 3            # 实际场地拣货
    PICKING_SIM = 4             # 仿真场地拣货
    ROAD_SIGN_RECOGNITION = 5   # 路标识别
    LINE_FOLLOWING = 6          # 视觉巡线
    OBSTACLE_AVOIDANCE = 7      # 避障
    DELIVERY = 8                # 送达终点
    FINISHED = 9                # 任务完成


class MainController:
    """主控制器类"""

    def __init__(self):
        rospy.init_node('main_controller', anonymous=True)

        # 获取参数
        self.debug = rospy.get_param('~debug', False)
        self.budget = 20.0  # 初始预算20元
        self.current_state = TaskState.IDLE

        # 任务数据
        self.task_items = []        # 任务物品列表
        self.picked_items = []      # 已拣选物品
        self.total_cost = 0.0       # 总花费
        self.target_room = None     # 仿真目标房间

        # 位置信息
        self.current_pose = None

        # 发布者
        self.cmd_vel_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
        self.state_pub = rospy.Publisher('/task_state', String, queue_size=10)
        self.nav_goal_pub = rospy.Publisher('/navigation/goal', String, queue_size=10)
        self.speech_pub = rospy.Publisher('/voice/speak', String, queue_size=10)

        # 订阅者
        rospy.Subscriber('/voice/wakeup', Bool, self.wakeup_callback)
        rospy.Subscriber('/voice/intent', String, self.intent_callback)
        rospy.Subscriber('/voice/command', String, self.voice_command_callback)
        rospy.Subscriber('/vision/qrcode', String, self.qrcode_callback)
        rospy.Subscriber('/vision/object', String, self.object_callback)
        rospy.Subscriber('/vision/road_sign', String, self.road_sign_callback)
        rospy.Subscriber('/navigation/status', String, self.nav_status_callback)
        rospy.Subscriber('/simulation/result', String, self.sim_result_callback)
        rospy.Subscriber('/odom', Odometry, self.odom_callback)

        rospy.loginfo("主控制器已启动")

    def odom_callback(self, msg):
        """里程计回调"""
        self.current_pose = msg.pose.pose

    def wakeup_callback(self, msg):
        """语音唤醒回调"""
        if msg.data:
            rospy.loginfo("收到语音唤醒信号")
            self.transition_to(TaskState.WAKE_UP)
            self.start_mission()

    def intent_callback(self, msg):
        """语音意图识别回调"""
        try:
            intent = json.loads(msg.data)
            rospy.loginfo(f"识别到意图: {intent}")
            self.handle_voice_intent(intent)
        except json.JSONDecodeError:
            rospy.logwarn("意图解析失败")

    def voice_command_callback(self, msg):
        """语音命令回调 (来自voice_manager)"""
        try:
            data = json.loads(msg.data)
            action = data.get('action', '')
            if action == 'start':
                self.start_mission()
            elif action == 'stop':
                self.stop_robot()
                self.speak("任务已停止")
            elif action == 'cancel':
                self.stop_robot()
                self.transition_to(TaskState.IDLE)
                self.speak("任务已取消")
        except json.JSONDecodeError:
            rospy.logwarn("语音命令解析失败")

    def handle_voice_intent(self, intent):
        """处理语音意图"""
        action = intent.get('action', '')
        if action == 'start':
            if self.current_state == TaskState.IDLE:
                self.start_mission()
        elif action == 'stop':
            self.stop_robot()
        elif action == 'repeat':
            # 重复最后一条语音播报
            pass
        elif action == 'status':
            state_names = {
                TaskState.IDLE: "空闲",
                TaskState.WAKE_UP: "已唤醒",
                TaskState.TASK_RECEIVE: "领取任务中",
                TaskState.PICKING_REAL: "拣货中",
                TaskState.PICKING_SIM: "仿真拣货中",
                TaskState.ROAD_SIGN_RECOGNITION: "路标识别中",
                TaskState.LINE_FOLLOWING: "巡线中",
                TaskState.OBSTACLE_AVOIDANCE: "避障中",
                TaskState.DELIVERY: "送货中",
                TaskState.FINISHED: "已完成",
            }
            cn_state = state_names.get(self.current_state, "未知")
            self.speak(f"当前状态: {cn_state}，已花费{self.total_cost}元")

    def qrcode_callback(self, msg):
        """二维码识别回调"""
        if self.current_state == TaskState.TASK_RECEIVE:
            try:
                data = json.loads(msg.data)
                self.task_items = data.get('items', [])
                rospy.loginfo(f"任务物品: {self.task_items}")
                self.speak(f"本次采购任务为{','.join(self.task_items)}")
                self.transition_to(TaskState.PICKING_REAL)
            except json.JSONDecodeError:
                rospy.logwarn("二维码数据解析失败")

    def object_callback(self, msg):
        """物体识别回调"""
        if self.current_state == TaskState.PICKING_REAL:
            try:
                data = json.loads(msg.data)
                item = data.get('item', '')
                if item in self.task_items:
                    self.picked_items.append(item)
                    self.total_cost += data.get('price', 0)
                    self.speak(f"我已取到{item}")
                    rospy.loginfo(f"已拣选: {item}, 当前花费: {self.total_cost}")
            except json.JSONDecodeError:
                rospy.logwarn("物体数据解析失败")

    def road_sign_callback(self, msg):
        """路标识别回调"""
        if self.current_state == TaskState.ROAD_SIGN_RECOGNITION:
            try:
                data = json.loads(msg.data)
                intersection = data.get('intersection', '')
                status = data.get('status', '')
                if status == 'green':
                    self.speak(f"路口{intersection}可通过")
                    self.transition_to(TaskState.LINE_FOLLOWING)
            except json.JSONDecodeError:
                rospy.logwarn("路标数据解析失败")

    def nav_status_callback(self, msg):
        """导航状态回调"""
        status = msg.data
        rospy.loginfo(f"导航状态: {status}")

        if status == 'arrived':
            self.handle_arrival()

    def sim_result_callback(self, msg):
        """仿真结果回调"""
        if self.current_state == TaskState.PICKING_SIM:
            try:
                data = json.loads(msg.data)
                self.target_room = data.get('room', '')
                self.picked_items.append(data.get('item', ''))
                self.total_cost += data.get('price', 0)
                self.speak(f"仿真任务已完成，目标货物位于{self.target_room}房间")
                self.transition_to(TaskState.ROAD_SIGN_RECOGNITION)
            except json.JSONDecodeError:
                rospy.logwarn("仿真结果解析失败")

    def handle_arrival(self):
        """处理到达目标点"""
        state_actions = {
            TaskState.WAKE_UP: self.receive_task,
            TaskState.PICKING_REAL: self.wait_for_simulation,
            TaskState.ROAD_SIGN_RECOGNITION: self.recognize_road_sign,
            TaskState.LINE_FOLLOWING: self.navigate_to_goal,
            TaskState.DELIVERY: self.finish_mission,
        }
        action = state_actions.get(self.current_state)
        if action:
            action()

    def start_mission(self):
        """开始任务"""
        rospy.loginfo("任务开始，前往任务领取区")
        self.send_nav_goal("task_receive_area")
        self.transition_to(TaskState.TASK_RECEIVE)

    def receive_task(self):
        """接收任务"""
        rospy.loginfo("到达任务领取区，开始识别二维码")

    def wait_for_simulation(self):
        """等待仿真任务完成"""
        rospy.loginfo("到达等待区，等待仿真任务完成")
        self.transition_to(TaskState.PICKING_SIM)

    def recognize_road_sign(self):
        """识别路标"""
        rospy.loginfo("到达路标识别区，开始识别路标")

    def navigate_to_goal(self):
        """导航到终点"""
        rospy.loginfo("开始巡线导航到终点")
        self.send_nav_goal("delivery_goal")

    def finish_mission(self):
        """完成任务"""
        change = self.budget - self.total_cost
        items_str = ','.join(self.picked_items) if self.picked_items else "无"
        self.speak(f"我已完成货物采购任务，本次采购货物为{items_str}，总计花费{self.total_cost}元，需找零{change}元")
        self.transition_to(TaskState.FINISHED)
        rospy.loginfo("任务完成!")

    def transition_to(self, new_state):
        """状态转换"""
        old_state = self.current_state
        self.current_state = new_state
        state_msg = String()
        state_msg.data = new_state.name
        self.state_pub.publish(state_msg)
        rospy.loginfo(f"状态转换: {old_state.name} -> {new_state.name}")

    def speak(self, text):
        """语音播报"""
        msg = String()
        msg.data = text
        self.speech_pub.publish(msg)

    def send_nav_goal(self, goal_name):
        """发送导航目标"""
        msg = String()
        msg.data = json.dumps({'goal': goal_name})
        self.nav_goal_pub.publish(msg)

    def stop_robot(self):
        """停止机器人"""
        twist = Twist()
        twist.linear.x = 0
        twist.angular.z = 0
        self.cmd_vel_pub.publish(twist)

    def run(self):
        """主循环"""
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            rate.sleep()


if __name__ == '__main__':
    try:
        controller = MainController()
        controller.run()
    except rospy.ROSInterruptException:
        pass
