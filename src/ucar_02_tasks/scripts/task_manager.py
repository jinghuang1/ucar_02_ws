#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
U-CAR-02 任务管理器
负责管理任务队列、执行状态和结果记录
"""

import rospy
import json
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped

class TaskManager:
    def __init__(self):
        rospy.init_node('task_manager', anonymous=True)

        self.debug = rospy.get_param('~debug', False)
        self.task_queue = []
        self.current_task = None
        self.task_results = {}

        # 订阅任务相关话题
        rospy.Subscriber('/task/new', String, self.new_task_callback)
        rospy.Subscriber('/task/cancel', String, self.cancel_task_callback)
        rospy.Subscriber('/navigation/status', String, self.nav_status_callback)
        rospy.Subscriber('/vision/object', String, self.object_callback)

        # 发布任务状态
        self.task_status_pub = rospy.Publisher('/task/status', String, queue_size=10)
        self.task_command_pub = rospy.Publisher('/task/command', String, queue_size=10)

        rospy.loginfo("任务管理器已启动")

    def new_task_callback(self, msg):
        """接收新任务"""
        try:
            task = json.loads(msg.data)
            task_id = task.get('id', len(self.task_queue))
            task_type = task.get('type', 'unknown')
            task_data = task.get('data', {})

            self.task_queue.append({
                'id': task_id,
                'type': task_type,
                'data': task_data,
                'status': 'pending'
            })

            rospy.loginfo(f"新任务加入队列: {task_type} (ID: {task_id})")
            self.publish_task_status()

            # 如果没有当前任务，开始执行
            if self.current_task is None:
                self.execute_next_task()

        except json.JSONDecodeError:
            rospy.logwarn("任务数据解析失败")

    def cancel_task_callback(self, msg):
        """取消任务"""
        try:
            data = json.loads(msg.data)
            task_id = data.get('id')
            if task_id == 'all':
                self.task_queue = []
                self.current_task = None
                rospy.loginfo("所有任务已取消")
            else:
                # 从队列中移除
                self.task_queue = [t for t in self.task_queue if t['id'] != task_id]
                if self.current_task and self.current_task['id'] == task_id:
                    self.current_task = None
                    rospy.loginfo(f"任务 {task_id} 已取消")
                self.publish_task_status()
        except:
            rospy.logwarn("取消任务数据解析失败")

    def nav_status_callback(self, msg):
        """导航状态回调"""
        if self.current_task and self.current_task['type'] == 'navigation':
            status = msg.data
            if status == 'arrived':
                self.task_completed('success', '到达目标点')
            elif status == 'failed':
                self.task_completed('failed', '导航失败')

    def object_callback(self, msg):
        """物体识别回调"""
        if self.current_task and self.current_task['type'] == 'pick':
            try:
                data = json.loads(msg.data)
                item = data.get('item', '')
                target_item = self.current_task['data'].get('item', '')
                if item == target_item:
                    self.task_completed('success', f'已拣选物品: {item}')
            except:
                pass

    def execute_next_task(self):
        """执行下一个任务"""
        if not self.task_queue:
            self.current_task = None
            rospy.loginfo("任务队列为空")
            return

        # 获取下一个待处理任务
        for task in self.task_queue:
            if task['status'] == 'pending':
                self.current_task = task
                task['status'] = 'executing'
                rospy.loginfo(f"开始执行任务: {task['type']} (ID: {task['id']})")
                self.publish_task_status()
                self.send_task_command(task)
                break

    def send_task_command(self, task):
        """发送任务命令到相应模块"""
        cmd = {
            'task_id': task['id'],
            'type': task['type'],
            'data': task['data']
        }
        msg = String()
        msg.data = json.dumps(cmd)
        self.task_command_pub.publish(msg)

        # 根据任务类型发布到不同话题
        if task['type'] == 'navigation':
            nav_goal = PoseStamped()
            # 这里可以设置目标点
            # 简化处理，实际应发布到导航栈
            pass
        elif task['type'] == 'pick':
            # 发布到视觉模块
            pass

    def task_completed(self, result, message=''):
        """任务完成处理"""
        if not self.current_task:
            return

        task_id = self.current_task['id']
        self.task_results[task_id] = {
            'result': result,
            'message': message
        }

        # 更新队列中任务状态
        for task in self.task_queue:
            if task['id'] == task_id:
                task['status'] = 'completed'
                break

        rospy.loginfo(f"任务 {task_id} 完成: {result} - {message}")
        self.current_task = None
        self.publish_task_status()

        # 执行下一个任务
        self.execute_next_task()

    def publish_task_status(self):
        """发布任务状态"""
        status = {
            'current': self.current_task,
            'queue': self.task_queue,
            'results': self.task_results
        }
        msg = String()
        msg.data = json.dumps(status)
        self.task_status_pub.publish(msg)

    def run(self):
        """主循环"""
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            rate.sleep()

if __name__ == '__main__':
    try:
        manager = TaskManager()
        manager.run()
    except rospy.ROSInterruptException:
        pass