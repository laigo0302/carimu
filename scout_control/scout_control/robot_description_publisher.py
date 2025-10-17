#!/usr/bin/env python3
# 顶部导入位置
import os
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from ament_index_python.packages import get_package_share_directory
import subprocess

SIMPLE_URDF = '''
<?xml version="1.0"?>
<robot name="scout_mini">
  <link name="base_link">
    <visual>
      <geometry><box size="0.56 0.40 0.18"/></geometry>
      <material name="blue"><color rgba="0.2 0.2 0.8 1.0"/></material>
    </visual>
    <collision><geometry><box size="0.56 0.40 0.18"/></geometry></collision>
    <inertial><mass value="15.0"/><inertia ixx="0.2" ixy="0" ixz="0" iyy="0.3" iyz="0" izz="0.4"/></inertial>
  </link>
  <link name="laser">
    <visual><geometry><cylinder radius="0.05" length="0.07"/></geometry></visual>
  </link>
  <joint name="base_to_laser" type="fixed">
    <parent link="base_link"/><child link="laser"/><origin xyz="0.1 0 0.1" rpy="0 0 0"/>
  </joint>
</robot>
'''

def load_urdf_text() -> str:
    # 1) 优先使用完整组合模型（去掉 world->base_link，避免TF冲突）
    try:
        pkg = get_package_share_directory('niryo_one_description')
        xacro_file = os.path.join(pkg, 'urdf', 'niryo_scout_full.urdf.xacro')
        if os.path.exists(xacro_file):
            result = subprocess.run(['xacro', xacro_file, 'prefix:=arm'], capture_output=True, text=True)
            if result.returncode == 0 and result.stdout.strip():
                return result.stdout
    except Exception:
        pass

    # 2) 回退：仅机械臂 xacro
    try:
        pkg = get_package_share_directory('niryo_one_description')
        xacro_file = os.path.join(pkg, 'urdf', 'niryo_one.urdf.xacro')
        if os.path.exists(xacro_file):
            result = subprocess.run(['xacro', xacro_file, 'prefix:=arm'], capture_output=True, text=True)
            if result.returncode == 0 and result.stdout.strip():
                return result.stdout
    except Exception:
        pass

    # 3) 再回退：scout_control 包内 urdf/xacro（正确路径）
    try:
        pkg = get_package_share_directory('scout_control')
        candidates = [
            os.path.join(pkg, 'urdf', 'scout_robot.urdf'),
            os.path.join(pkg, 'urdf', 'scout_robot.xacro'),
        ]
        for path in candidates:
            if os.path.exists(path):
                if path.endswith('.xacro'):
                    result = subprocess.run(['xacro', path], capture_output=True, text=True)
                    if result.returncode == 0 and result.stdout.strip():
                        return result.stdout
                else:
                    with open(path, 'r', encoding='utf-8') as f:
                        txt = f.read()
                        if txt.strip():
                            return txt
    except Exception:
        pass

    # 4) 最终回退：内置简易 URDF（仅在完全找不到模型时使用）
    return SIMPLE_URDF

class RobotDescriptionPublisher(Node):
    def __init__(self):
        super().__init__('robot_description_publisher')
        qos = QoSProfile(depth=1)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL  # 持久化发布，RViz 后订阅也能收到
        self.pub = self.create_publisher(String, '/robot_description', qos)
        self.urdf_txt = load_urdf_text()
        # 基础校验，避免发布空/坏 URDF 让RViz崩溃
        if not isinstance(self.urdf_txt, str) or '<robot' not in self.urdf_txt:
            self.get_logger().warn('URDF 文本不合法或为空，回退到 SIMPLE_URDF，避免 RViz 崩溃')
            self.urdf_txt = SIMPLE_URDF

        # 定时重复发布，便于 RViz 重启后自动获得
        self.timer = self.create_timer(1.0, self.publish_once)
        self.get_logger().info('robot_description_publisher started, publishing on /robot_description')

    def publish_once(self):
        msg = String()
        msg.data = self.urdf_txt
        self.pub.publish(msg)

def main():
    rclpy.init()
    node = RobotDescriptionPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

