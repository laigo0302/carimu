# Scout Mini ROS2 控制系统使用说明

## 概述

本系统实现了标准的ROS2机器人控制架构，支持通过`/cmd_vel`话题控制Scout Mini小车，并在RViz中实时显示机器人运动状态。

## 控制链路

```
键盘输入 → teleop_twist_keyboard → /cmd_vel话题 → scout_base_node → CAN总线 → 机器人硬件
                                                                    ↓
RViz显示 ← TF变换 ← 里程计计算 ← 状态反馈 ←------------------------┘
```

## 文件结构

```
scout_control/
├── scout_control/
│   ├── scout_base_node.py      # 核心控制节点
│   └── scout_keyboard_control.py # 原始CAN控制程序
├── launch/
│   ├── scout_teleop.launch.py   # 完整控制系统启动文件
│   └── test_scout_control.launch.py # 测试启动文件
├── config/
│   └── scout_navigation.rviz    # RViz配置文件
├── test_cmd_vel.py             # /cmd_vel话题测试脚本
└── README_ROS2_Control.md      # 本说明文档
```

## 使用方法

### 1. 构建包

```bash
cd /path/to/armrobot
colcon build --packages-select scout_control
source install/setup.bash  # Linux
# 或
source install/setup.ps1   # Windows PowerShell
```

### 2. 启动完整控制系统

```bash
# 启动完整系统（包括RViz和键盘控制）
ros2 launch scout_control scout_teleop.launch.py

# 或者启动测试系统（不包括键盘控制）
ros2 launch scout_control test_scout_control.launch.py
```

### 3. 手动控制测试

如果需要单独测试`/cmd_vel`话题：

```bash
# 终端1：启动scout_base_node
ros2 run scout_control scout_base_node

# 终端2：使用测试脚本
python3 test_cmd_vel.py
# 使用WASD键控制，Q键退出

# 或使用标准的teleop_twist_keyboard
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

### 4. 监控系统状态

```bash
# 查看话题列表
ros2 topic list

# 监控/cmd_vel话题
ros2 topic echo /cmd_vel

# 监控里程计话题
ros2 topic echo /odom

# 查看TF变换
ros2 run tf2_tools view_frames
```

## 主要组件说明

### scout_base_node.py

- **功能**: 核心控制节点，连接ROS2话题与CAN总线
- **订阅**: `/cmd_vel` (geometry_msgs/Twist)
- **发布**: `/odom` (nav_msgs/Odometry), TF变换 (odom→base_link)
- **特性**: 里程计计算、速度限制、安全停止

### scout_teleop.launch.py

- **功能**: 启动完整的控制和可视化系统
- **包含**: scout_base_node, teleop_twist_keyboard, robot_state_publisher, rviz2
- **参数**: `use_sim_time`, `start_rviz`

### scout_navigation.rviz

- **功能**: RViz配置文件，预设显示机器人模型、里程计轨迹
- **显示**: RobotModel, Odometry, TF, Grid
- **准备**: 为未来激光雷达SLAM预留配置

## 故障排除

### 1. CAN总线连接问题

```bash
# 检查CAN接口
ip link show can0

# 重新配置CAN接口
sudo ip link set can0 type can bitrate 500000
sudo ip link set up can0
```

### 2. RViz中看不到机器人模型

- 检查`robot_state_publisher`是否正常运行
- 确认URDF文件路径正确
- 检查TF变换是否发布

### 3. 机器人不响应/cmd_vel命令

- 检查`scout_base_node`是否正常运行
- 确认CAN总线连接正常
- 检查速度限制设置

### 4. 里程计不准确

- 调整`scout_base_node.py`中的轮子参数
- 检查编码器反馈
- 考虑添加IMU融合

## 扩展功能

### 添加激光雷达

1. 在`scout_navigation.rviz`中添加LaserScan显示
2. 修改launch文件包含激光雷达驱动
3. 配置SLAM算法（如nav2）

### 添加导航功能

1. 集成nav2导航栈
2. 配置代价地图
3. 设置路径规划参数

## 参数配置

### scout_base_node参数

- `wheel_base`: 轮距 (默认: 0.498m)
- `wheel_radius`: 轮子半径 (默认: 0.165m)
- `max_linear_speed`: 最大线速度 (默认: 2.0 m/s)
- `max_angular_speed`: 最大角速度 (默认: 2.0 rad/s)
- `can_interface`: CAN接口名称 (默认: 'can0')

## 注意事项

1. 确保CAN总线正确连接和配置
2. 运行前检查机器人周围环境安全
3. 首次使用时建议降低速度限制
4. 定期检查里程计精度并校准
5. 保持ROS2环境变量正确设置