# U-CAR-02 智慧生活挑战赛

基于 ROS (Catkin) 的智能车竞赛项目，参加**第二十届全国大学生智能汽车竞赛 — 讯飞创意组"智慧生活挑战赛"**。

## 比赛概述

模拟机器人在城市生活场景中协助完成货物采购及运送全流程，分为四个阶段：

| 阶段 | 任务 | 核心技术 |
|------|------|----------|
| **启程** | 语音唤醒启动 | 语音交互 (ASR/TTS) |
| **执行** | 二维码领取任务 → 物品拣选 | 机器视觉、深度学习 |
| **穿梭** | 路标识别 → 路径导航 → 视觉巡线 | SLAM、路径规划、PID 控制 |
| **归航** | 避障归程 → 精准入库 → 语音播报结果 | 激光雷达避障、状态机 |

## 项目结构

```
ucar_02_ws/
├── src/
│   ├── ucar_02_bringup/       # 主启动包
│   │   ├── scripts/
│   │   │   ├── main_controller.py        # 主控制器 (状态机)
│   │   │   └── cmd_vel_multiplexer.py    # cmd_vel 多路复用器
│   │   ├── launch/
│   │   │   ├── ucar_02.launch            # 主启动文件
│   │   │   └── simulation.launch         # 仿真启动文件
│   │   └── config/
│   │       └── competition_params.yaml   # 比赛参数
│   │
│   ├── ucar_02_description/   # 机器人描述
│   │   ├── urdf/ucar_02.urdf             # 机器人URDF模型
│   │   └── launch/                        # 加载/生成启动文件
│   │
│   ├── ucar_02_vision/        # 视觉模块
│   │   ├── scripts/
│   │   │   ├── vision_manager.py         # 视觉管理器 (模式切换)
│   │   │   ├── qrcode_detector.py        # 二维码识别
│   │   │   ├── object_detector.py        # 物品识别 (HSV+DNN)
│   │   │   ├── road_sign_detector.py     # 路标识别 (颜色分割)
│   │   │   └── line_follower.py          # 视觉巡线 (PID)
│   │   ├── models/                        # DNN模型文件
│   │   ├── templates/                     # 路标模板图片
│   │   ├── config/vision_params.yaml     # 视觉参数
│   │   └── launch/vision.launch          # 视觉启动文件
│   │
│   ├── ucar_02_navigation/    # 导航模块
│   │   ├── scripts/
│   │   │   ├── navigation_manager.py     # 导航管理器 (move_base)
│   │   │   └── obstacle_avoider.py       # 激光雷达避障
│   │   ├── config/
│   │   │   ├── navigation_params.yaml    # 导航参数
│   │   │   ├── amcl_params.yaml          # AMCL参数
│   │   │   ├── costmap_common_params.yaml
│   │   │   ├── local_costmap_params.yaml
│   │   │   ├── global_costmap_params.yaml
│   │   │   └── base_local_planner_params.yaml
│   │   ├── maps/                          # 场地地图
│   │   └── launch/navigation.launch      # 导航启动文件
│   │
│   ├── ucar_02_tasks/         # 任务管理
│   │   ├── scripts/
│   │   │   ├── task_manager.py           # 任务队列管理
│   │   │   └── task_planner.py           # 任务规划 (预算约束)
│   │   └── launch/tasks.launch
│   │
│   ├── ucar_02_voice/         # 语音模块
│   │   ├── scripts/
│   │   │   ├── voice_manager.py          # 语音管理器
│   │   │   ├── asr_node.py               # 语音识别 (讯飞SDK)
│   │   │   └── tts_node.py               # 语音合成 (讯飞SDK)
│   │   ├── config/voice_params.yaml      # 讯飞凭证
│   │   └── launch/voice.launch
│   │
│   └── ucar_02_simulation/    # 仿真环境
│       └── worlds/competition.world      # Gazebo比赛场地
│
├── build/                     # 编译生成 (不纳入版本控制)
├── devel/                     # 开发环境 (不纳入版本控制)
└── .gitignore
```

## 环境要求

- **操作系统**: Ubuntu 20.04 / 22.04 (推荐)
- **ROS**: Noetic (Ubuntu 20.04) / Humble (Ubuntu 22.04)
- **Gazebo**: 9.0+ (仿真)
- **Python**: 3.8+
- **依赖包**:
  ```bash
  sudo apt install ros-noetic-usb-cam
  sudo apt install ros-noetic-map-server
  sudo apt install ros-noetic-amcl
  sudo apt install ros-noetic-move-base
  sudo apt install ros-noetic-gazebo-ros
  sudo apt install ros-noetic-gazebo-ros-control
  sudo apt install ros-noetic-joint-state-publisher
  sudo apt install ros-noetic-robot-state-publisher
  ```

## 编译

```bash
cd ucar_02_ws
catkin_make
source devel/setup.bash
```

## 运行

### 仿真模式

```bash
# 启动 Gazebo + 全部功能模块
roslaunch ucar_02_bringup simulation.launch
```

### 实车模式

```bash
# 启动全部功能模块 (不启动 Gazebo)
roslaunch ucar_02_bringup ucar_02.launch
```

## 配置

### 讯飞语音凭证

编辑 `src/ucar_02_voice/config/voice_params.yaml`，填入你的讯飞开放平台凭证：
- 访问 https://console.xfyun.cn/ 注册并创建应用
- 获取 APPID、APIKey、APISecret

### 场地坐标

各区域的坐标在以下文件中需要保持同步：
- `config/navigation_params.yaml`
- `config/competition_params.yaml`
- `worlds/competition.world`

## 话题通信架构

```
语音:  /voice/wakeup    → main_controller
       /voice/intent    → main_controller
       /voice/speak     → tts_node

视觉:  /vision/qrcode   → main_controller, task_planner
       /vision/object   → main_controller, task_manager
       /vision/road_sign → main_controller
       /vision/status   → 各视觉子节点 (模式切换)

导航:  /navigation/goal  → navigation_manager
       /navigation/status → main_controller, task_manager

控制:  /cmd_vel_nav     → cmd_vel_multiplexer (move_base)
       /cmd_vel_line    → cmd_vel_multiplexer (巡线)
       /cmd_vel_obstacle → cmd_vel_multiplexer (避障)
       /cmd_vel         → 机器人底盘 (复用器输出)

任务:  /task_state      → 各模块 (状态同步)
       /task/plan       → task_manager
```

## 任务流程详解

1. **语音唤醒**: ASR 检测到 "小飞小飞快速出发执行任务" → 状态转入 WAKE_UP
2. **任务领取**: 导航到任务领取区 → 二维码识别获取物品清单 → 状态转入 PICKING_REAL
3. **物品拣选**: 在拣货区识别目标物品 → 记录物品和价格 → 控制预算
4. **仿真任务**: 完成仿真拣货 → 获取目标房间信息
5. **路标识别**: 导航到路标识別区 → 检测红绿灯状态 → 等待绿灯
6. **视觉巡线**: 基于视觉的线条跟踪 → PID控制转向
7. **送货**: 导航到送货入口 → 避障 → 到达终点
8. **语音播报**: 停车入库 → 播报采购物品总价和找零

## 评分要点

- 任务完成度 (四个阶段是否全部完成)
- 导航精度 (SLAM建图与路径规划准确度)
- 识别稳定性 (物品识别、路标识别的鲁棒性)
- 避障能力 (碰撞次数、压线次数)
- 语音交互 (唤醒准确率、播报格式)
- 时间加分 (规定时间内完成)
