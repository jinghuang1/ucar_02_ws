#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
U-CAR-02 任务规划器
根据预算和物品价格规划最优采购任务
"""

import rospy
import json
import heapq
from std_msgs.msg import String

class TaskPlanner:
    def __init__(self):
        rospy.init_node('task_planner', anonymous=True)

        self.budget = rospy.get_param('~budget', 20.0)
        self.item_prices = {}  # 物品价格表
        self.task_items = []   # 任务物品列表

        # 订阅话题
        rospy.Subscriber('/vision/qrcode', String, self.qrcode_callback)
        rospy.Subscriber('/task/request', String, self.task_request_callback)

        # 发布话题
        self.task_plan_pub = rospy.Publisher('/task/plan', String, queue_size=10)
        self.suggestion_pub = rospy.Publisher('/voice/suggestion', String, queue_size=10)

        # 加载价格表
        self.load_price_table()

        rospy.loginfo("任务规划器已启动")

    def load_price_table(self):
        """加载物品价格表"""
        # 从参数服务器获取价格表
        try:
            price_table = rospy.get_param('/items')
            self.item_prices = price_table
            rospy.loginfo(f"价格表加载成功，共 {len(self.item_prices)} 种物品")
        except:
            # 默认价格表
            self.item_prices = {
                'apple': 3.5,
                'banana': 4.0,
                'orange': 3.0,
                'tomato': 2.5,
                'cucumber': 2.0,
                'carrot': 1.5,
                'water': 1.5,
                'juice': 3.0,
                'cola': 2.5,
                'cake': 5.0,
                'cookie': 4.0,
                'icecream': 4.5
            }
            rospy.logwarn("使用默认价格表")

    def qrcode_callback(self, msg):
        """二维码识别回调"""
        try:
            data = json.loads(msg.data)
            items = data.get('items', [])
            if items:
                self.task_items = items
                rospy.loginfo(f"收到任务物品列表: {items}")
                self.plan_task()
        except json.JSONDecodeError:
            rospy.logwarn("二维码数据解析失败")

    def task_request_callback(self, msg):
        """任务请求回调"""
        try:
            data = json.loads(msg.data)
            request_type = data.get('type', '')
            if request_type == 'plan':
                self.plan_task()
            elif request_type == 'suggestion':
                self.provide_suggestion()
        except:
            rospy.logwarn("任务请求解析失败")

    def plan_task(self):
        """规划任务"""
        if not self.task_items:
            rospy.logwarn("没有任务物品，无法规划")
            return

        # 计算总价
        total_cost = 0.0
        missing_items = []
        for item in self.task_items:
            if item in self.item_prices:
                total_cost += self.item_prices[item]
            else:
                missing_items.append(item)

        # 检查预算
        if total_cost > self.budget:
            rospy.logwarn(f"预算不足! 需要: {total_cost}, 预算: {self.budget}")
            self.suggest_alternative()
            return

        # 生成任务计划
        plan = {
            'items': self.task_items,
            'total_cost': total_cost,
            'remaining_budget': self.budget - total_cost,
            'missing_items': missing_items,
            'status': 'feasible' if not missing_items else 'missing_items'
        }

        # 发布任务计划
        msg = String()
        msg.data = json.dumps(plan)
        self.task_plan_pub.publish(msg)

        rospy.loginfo(f"任务规划完成: 总价 {total_cost}, 剩余预算 {plan['remaining_budget']}")

        # 语音提示
        if missing_items:
            self.speak(f"任务物品中有{len(missing_items)}种不在价格表中")
        else:
            self.speak(f"任务规划完成，总花费{total_cost}元，剩余{plan['remaining_budget']}元")

    def suggest_alternative(self):
        """建议替代方案"""
        # 使用贪心算法选择不超过预算的物品组合
        available_items = []
        for item, price in self.item_prices.items():
            if price <= self.budget:
                available_items.append((price, item))

        # 按价格排序
        available_items.sort()

        selected = []
        total = 0.0
        for price, item in available_items:
            if total + price <= self.budget:
                selected.append(item)
                total += price

        suggestion = {
            'type': 'alternative',
            'suggested_items': selected,
            'total_cost': total,
            'original_items': self.task_items
        }

        msg = String()
        msg.data = json.dumps(suggestion)
        self.suggestion_pub.publish(msg)

        rospy.loginfo(f"建议替代物品: {selected}, 总价: {total}")
        self.speak(f"预算不足，建议采购{','.join(selected)}，总价{total}元")

    def provide_suggestion(self):
        """提供采购建议"""
        # 随机推荐几种物品组合
        import random
        all_items = list(self.item_prices.keys())
        num_items = random.randint(2, 5)
        selected = random.sample(all_items, num_items)

        total = sum(self.item_prices[item] for item in selected)
        while total > self.budget and len(selected) > 1:
            selected.pop()
            total = sum(self.item_prices[item] for item in selected)

        suggestion = {
            'type': 'random_suggestion',
            'items': selected,
            'total_cost': total
        }

        msg = String()
        msg.data = json.dumps(suggestion)
        self.suggestion_pub.publish(msg)

        rospy.loginfo(f"随机建议: {selected}, 总价: {total}")
        self.speak(f"建议采购{','.join(selected)}，总价{total}元")

    def speak(self, text):
        """语音播报"""
        msg = String()
        msg.data = text
        self.suggestion_pub.publish(msg)

    def run(self):
        """主循环"""
        rate = rospy.Rate(1)
        while not rospy.is_shutdown():
            rate.sleep()

if __name__ == '__main__':
    try:
        planner = TaskPlanner()
        planner.run()
    except rospy.ROSInterruptException:
        pass