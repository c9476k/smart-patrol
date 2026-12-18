# Smart Patrol · 智慧社区移动巡检机器人

基于 **ROS 1 + Gazebo 9 + YOLOv5** 的智慧社区移动巡检仿真系统：差速巡检小车在 Gazebo 虚拟社区中建图、定位、按航点自主巡航，同时用 YOLOv5 对车载相机画面做六类目标检测，覆盖社区人员、非社区人员、红绿灯与车牌区域。

> 课程实训项目（无人驾驶建模与仿真实践）· 仿真环境验证

---

## 功能特性

- **建图与定位**：Gazebo 9 虚拟社区场景，gmapping 建图，AMCL 定位，`map_server` 加载预建地图
- **路径规划**：`move_base` 全局 / 局部规划，代价地图与 DWA 局部规划参数已针对小车调优
- **航点巡航**：`auto_patrol.py` 读取 `maps/waypoints.yaml`，通过 `move_base` action 依次到达 13 个航点；单点失败自动重试 2 次，仍失败则跳过，支持循环巡航
- **视觉检测**：YOLOv5 六类目标检测（`community_person` / `non_resident` / `red_light` / `yellow_light` / `green_light` / `license_plate`）
- **推理优化**：图像采集与推理线程解耦，队列只保留最新帧；过期帧丢弃（`frame_timeout` 0.1 s）；修复 BGR / RGB 通道顺序问题
- **任务状态**：`/patrol/status` 与 `/patrol/current_waypoint` 话题实时输出巡航状态
- **仿真模型**：URDF / xacro 差速小车（0.25 × 0.18 × 0.08 m），2D 激光雷达 + 前视 RGB 相机

---

## 系统架构

```
   Gazebo 9 虚拟社区 (4.2 m × 4.2 m 地面，人员立牌、红绿灯、车位、建筑)
        │  /scan (2D LiDAR)   /patrol_camera/image_raw (RGB)   /odom
        ▼
  ┌─────────────────────────────┐      ┌──────────────────────────────┐
  │  SLAM / 定位                │      │  yolo_unified_detector.py     │
  │  gmapping → map_server      │      │  YOLOv5 → 6 类目标检测        │
  │  AMCL + 初始位姿对齐        │      │  队列丢旧帧 / 过期帧丢弃      │
  └─────────────┬───────────────┘      └──────────────┬───────────────┘
                │ /map  /amcl_pose                    │ /yolo/result_image
                ▼                                      ▼
  ┌─────────────────────────────┐              rqt_image_view / 可视化
  │  move_base (全局+局部规划)   │
  └─────────────┬───────────────┘
                │ MoveBaseAction
                ▼
  ┌─────────────────────────────┐
  │  auto_patrol.py             │  ← maps/waypoints.yaml (13 航点)
  │  航点巡航 · 重试/跳过 · 循环 │
  └─────────────────────────────┘  → /patrol/status, /patrol/current_waypoint
```

---

## 目录结构

```
smart_patrol/
├── CMakeLists.txt
├── package.xml
├── LICENSE
├── README.md
├── launch/
│   ├── spawn_robot.launch          # 启动 Gazebo + spawn 机器人
│   ├── mapping.launch              # gmapping 建图 + 初始位姿对齐
│   ├── localization.launch         # AMCL 定位 + move_base（RViz 点选航点调试）
│   ├── navigation.launch           # map_server + AMCL + move_base
│   ├── vision_detection.launch     # YOLOv5 检测节点
│   └── full_patrol.launch          # 一键：仿真 + 导航 + 视觉 + 自动巡航
├── config/
│   ├── amcl_params.yaml
│   ├── costmap_common_params.yaml
│   ├── global_costmap_params.yaml
│   ├── local_costmap_params.yaml
│   ├── base_local_planner_params.yaml
│   ├── move_base_params.yaml
│   └── patrol.rviz
├── maps/
│   ├── community_map.pgm           # 建图结果（占地图）
│   ├── community_map.yaml
│   ├── waypoints.yaml              # 13 个航点（map 坐标系）
│   └── crop_map.py                 # 把大地图裁剪到实际场地的小工具
├── scripts/
│   ├── auto_patrol.py              # 航点巡航主控（move_base action）
│   ├── keyboard_teleop.py          # 键盘遥控（WASD）
│   ├── waypoint_collector.py       # RViz 2D Nav Goal 点选 → 生成航点 yaml
│   ├── publish_initial_pose.py     # 发布初始位姿，使 map 坐标系 = Gazebo 世界坐标系
│   └── yolo_unified_detector.py    # YOLOv5 六类目标检测 ROS 节点
├── urdf/
│   └── patrol_robot.urdf.xacro     # 差速小车 + 2D 雷达 + RGB 相机（Gazebo 插件）
├── worlds/
│   └── community.world             # 虚拟社区场景
└── yolo/
    └── weights/
        └── best.pt                 # YOLOv5 训练权重（3.6 MB）
```

---

## 环境要求

| 组件 | 版本 / 说明 |
|---|---|
| OS | Ubuntu 20.04（ROS Noetic）或 18.04（ROS Melodic） |
| ROS | ROS 1：`gmapping`、`amcl`、`map_server`、`move_base`、`robot_state_publisher`、`xacro`、`rviz`、`rqt_image_view` |
| 仿真 | Gazebo 9（`gazebo_ros`） |
| Python | `rospy`、`PyYAML`、`numpy`、`opencv-python`、`torch`、`torchvision` |
| YOLOv5 | 本地克隆 [ultralytics/yolov5](https://github.com/ultralytics/yolov5) 到 `~/yolov5`（`torch.hub.load` 以 `source='local'` 加载） |

---

## 快速开始

```bash
# 1. 把本仓库放到 catkin 工作空间（目录名必须是 smart_patrol）
cd ~/catkin_ws/src
# git clone <本仓库地址> smart_patrol
cd ~/catkin_ws && catkin_make
source devel/setup.bash

# 2. 准备 YOLOv5 本地仓库与模型
git clone https://github.com/ultralytics/yolov5.git ~/yolov5
pip install -r ~/yolov5/requirements.txt
# 权重已随仓库提供：yolo/weights/best.pt

# 3. 一键运行：Gazebo + 导航 + YOLO + 自动巡航
roslaunch smart_patrol full_patrol.launch
```

可选：`use_rviz:=false` 关闭 RViz，`use_patrol:=false` 只起仿真与导航，`use_rqt_img:=true` 打开检测结果窗口。

### 分步调试

```bash
# 建图（另开终端用键盘遥控）
roslaunch smart_patrol mapping.launch
rosrun smart_patrol keyboard_teleop.py
rosrun map_server map_saver -f $(rospack find smart_patrol)/maps/community_map

# 定位 + 手动点选航点（RViz 2D Nav Goal）
roslaunch smart_patrol localization.launch
rosrun smart_patrol waypoint_collector.py     # 点击的航点自动写入 maps/waypoints.yaml

# 仅视觉检测
roslaunch smart_patrol full_patrol.launch use_patrol:=false
# 或单独起检测节点
roslaunch smart_patrol vision_detection.launch
```

---

## 主要节点与话题

| 节点 | 功能 |
|---|---|
| `auto_patrol.py` | 读取航点，调用 `move_base` action 逐点巡航；`~retries`（默认 2）、`~goal_timeout`（60 s）、`~loop`（true） |
| `yolo_unified_detector.py` | 订阅 `/patrol_camera/image_raw`，发布 `/yolo/result_image`；参数 `conf_threshold=0.35`、`iou_threshold=0.45`、`img_size=640`、`device=cpu`、`queue_max_size=1`、`frame_timeout=0.1` |
| `keyboard_teleop.py` | WASD 键盘遥控，20 Hz 发布 `cmd_vel` |
| `waypoint_collector.py` | 监听 RViz 的 2D Nav Goal，把位姿写入 `maps/waypoints.yaml` |
| `publish_initial_pose.py` | 启动后发布一次初始位姿，把 `map` 坐标系锚定到 Gazebo 世界坐标 |

| 话题 | 类型 | 说明 |
|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | 2D 激光雷达（720 线，360°，0.08–5.0 m，15 Hz） |
| `/patrol_camera/image_raw` | `sensor_msgs/Image` | 前视 RGB 相机（1280×720，30 Hz，水平 FOV 45°） |
| `/odom`、`/cmd_vel` | — | 差速驱动里程计与速度指令（50 Hz） |
| `/yolo/result_image` | `sensor_msgs/Image` | 带检测框与类别标注的结果图 |
| `/patrol/status` | `std_msgs/String` | `NAVIGATING / ARRIVED / SKIPPED / FINISHED / STOPPED` |
| `/patrol/current_waypoint` | `std_msgs/String` | 当前目标航点名称 |

---

## 关键实现说明

- **坐标系对齐**：Gazebo 差速里程计从 (0,0,0) 起步，直接建图会让 `map` 原点落在出生点，所有航点整体偏移。`publish_initial_pose.py` 把出生位姿发布到 `/initialpose`，使 `map` 坐标 = Gazebo 世界坐标，RViz 与 Gazebo 一致。
- **航点容错**：`auto_patrol.py` 对每个航点最多尝试 `retries + 1` 次，超时（60 s）自动 cancel 并重发；仍失败则发布 `SKIPPED` 继续下一个点，避免整个任务卡死。
- **视觉推理解耦**：相机回调只把 `(msg, stamp)` 放入最大长度 1 的队列（满则丢旧帧），独立推理线程取帧；超过 0.1 s 的过期帧直接丢弃，保证结果时效性。
- **颜色通道**：早期直接把 ROS `bgr8` 图像喂给 YOLO 导致颜色错乱，现按 `encoding` 判断并做 BGR→RGB 转换，同时把检测框裁剪到画面边界防止越界。
- **地图分辨率**：0.05 m/pixel，地图原点 `[-3.25, -3.30]`，与 4.2 m × 4.2 m 场地对应。

---

## 实测结果（课程实训报告）

- 六类目标（社区人员、非社区人员、红/黄/绿灯、车牌区域）在虚拟机 CPU 下约 **8–12 FPS**，单帧推理约 **80–120 ms**
- 巡检小车按 13 个航点巡航，可完成红绿灯识别停车、人员检测、车位巡检与统计报告
- 航点到达成功后按停留时间执行检测，再由下一航点继续

> 说明：以上帧率为实训报告记录的测试结果；本仓库不自带自动化测试脚本。

---

## 已知限制

- 仅在 Gazebo 仿真环境验证，未迁移到实车
- 车牌仅做**检测定位**（`license_plate` 类别），未实现字符级 OCR
- 巡航为固定航点顺序，未实现动态重规划
- `worlds/community.world` 原环境引用的外部材质文件（`/home/mw/...`）未随项目提供，已替换为中性灰材质；不影响导航与视觉逻辑
- `yolo/weights/best.pt` 由 YOLOv5 训练得到（`yolov5n`），运行需本地 YOLOv5 源码（默认 `~/yolov5`，可通过 `~yolov5_path` 参数指定）

---

## License

[MIT](LICENSE)
