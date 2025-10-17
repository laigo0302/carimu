#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""导航用最小速度运动控制程序。

- 订阅 `/cmd_vel`，将速度限制到机器人可行驶的最小值（默认 0.001 m/s, 0.001 rad/s）
- 应用与键盘控制相同的前后/左右补偿逻辑
- 通过 CAN 总线向底盘发送控制帧
"""

import struct
import threading
import time

import can
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

STOP_RELEASE_DELAY = 0.5  # seconds


class ScoutNavMinSpeedControl(Node):
    def __init__(self) -> None:
        super().__init__('scout_nav_min_speed_control')

        # 参数声明：速度上限与补偿系数
        self.max_linear_speed = self.declare_parameter('max_linear_speed', 0.001).value
        self.max_angular_speed = self.declare_parameter('max_angular_speed', 0.001).value
        self.linear_forward_scale = self.declare_parameter('linear_forward_scale', 1.0).value
        self.linear_backward_scale = self.declare_parameter('linear_backward_scale', 2.0).value
        self.angular_left_scale = self.declare_parameter('angular_left_scale', 1.0).value
        self.angular_right_scale = self.declare_parameter('angular_right_scale', 2.0).value
        self.linear_min_command = int(self.declare_parameter('linear_min_command', 0).value)
        self.angular_min_command = int(self.declare_parameter('angular_min_command', 0).value)
        self.command_timeout = self.declare_parameter('command_timeout', 0.3).value
        self.control_rate = self.declare_parameter('control_rate', 50.0).value
        self.can_channel = self.declare_parameter('can_channel', 'can2').value
        self.can_bitrate = int(self.declare_parameter('can_bitrate', 500000).value)
        self.stop_distance = self.declare_parameter('stop_distance', 0.30).value
        self.angular_stop_threshold = float(self.declare_parameter('angular_stop_threshold', 0.0005).value)
        self.angular_resume_threshold = float(self.declare_parameter('angular_resume_threshold', 0.0003).value)
        self.angular_deadband = float(self.declare_parameter('angular_deadband', 0.00005).value)
        self.max_turn_during_drive = float(self.declare_parameter('max_turn_during_drive', 0.0003).value)
        self.max_turn_during_drive_at_start = float(self.declare_parameter('max_turn_during_drive_at_start', 0.00015).value)
        self.straight_transition_linear_threshold = float(self.declare_parameter('straight_transition_linear_threshold', 0.00002).value)
        self.angular_slowdown_start = float(self.declare_parameter('angular_slowdown_start', 0.0008).value)
        self.linear_slowdown_min_scale = float(self.declare_parameter('linear_slowdown_min_scale', 0.2).value)
        self.angular_block_linear_threshold = float(self.declare_parameter('angular_block_linear_threshold', 0.00005).value)

        self.current_linear = 0.0
        self.current_angular = 0.0
        self.last_cmd_time = time.time()
        self.control_enabled = False
        self.running = True
        self.obstacle_detected = False
        self.last_obstacle_time = 0.0
        self.linear_block_active = False
        self.in_transition = False

        self.bus = self.setup_can_bus()
        self.subscription = self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.control_timer = self.create_timer(1.0 / max(self.control_rate, 1.0), self.control_loop)

        # 反馈线程（可选，用于打印底盘状态）
        self.feedback_thread = threading.Thread(target=self.monitor_feedback, daemon=True)
        self.feedback_thread.start()

        self.get_logger().info(
            '导航最小速度控制已启动: max_linear=%.6f m/s, max_angular=%.6f rad/s'
            % (self.max_linear_speed, self.max_angular_speed)
        )

    # ------------------------------------------------------------------
    #  CAN 接口与控制模式
    # ------------------------------------------------------------------
    def setup_can_bus(self):
        try:
            bus = can.interface.Bus(channel=self.can_channel, bustype='socketcan', bitrate=self.can_bitrate)
            self.get_logger().info(f'CAN 总线初始化成功: {self.can_channel}')
            return bus
        except Exception as exc:
            self.get_logger().error(f'CAN 初始化失败: {exc}')
            raise

    def enable_control_mode(self):
        if self.control_enabled or self.bus is None:
            return
        try:
            enable_msg = can.Message(arbitration_id=0x421, data=bytes([0x01]), is_extended_id=False)
            self.bus.send(enable_msg)
            self.control_enabled = True
            self.get_logger().info('已发送模式使能帧 (0x421)')
        except Exception as exc:
            self.get_logger().error(f'发送模式使能帧失败: {exc}')
            self.control_enabled = False

    # ------------------------------------------------------------------
    #  ROS 回调与控制循环
    # ------------------------------------------------------------------
    def cmd_vel_callback(self, msg: Twist):
        self.enable_control_mode()
        linear = float(msg.linear.x)
        angular = float(msg.angular.z)

        # 限幅到指定最小速度上限
        linear = max(min(linear, self.max_linear_speed), -self.max_linear_speed)
        angular = max(min(angular, self.max_angular_speed), -self.max_angular_speed)

        if abs(angular) <= self.angular_deadband:
            angular = 0.0

        stop_requested = (
            abs(angular) >= self.angular_stop_threshold and
            abs(linear) <= self.angular_block_linear_threshold
        )

        if stop_requested:
            self.linear_block_active = True
            self.in_transition = True
        elif self.linear_block_active and (
            abs(angular) <= self.angular_resume_threshold or
            (abs(linear) > self.angular_block_linear_threshold and abs(angular) < self.angular_slowdown_start)
        ):
            self.linear_block_active = False

        if self.linear_block_active:
            linear = 0.0
        else:
            limit = self.max_turn_during_drive_at_start if self.in_transition else self.max_turn_during_drive
            if abs(angular) > limit:
                angular = limit if angular > 0 else -limit
            linear = self._apply_linear_slowdown(linear, angular)
            if abs(linear) >= self.straight_transition_linear_threshold:
                self.in_transition = False

        self.current_linear = linear
        self.current_angular = angular
        self.last_cmd_time = time.time()

    def scan_callback(self, msg: LaserScan):
        ranges = [r for r in msg.ranges if msg.range_min < r < float('inf')]
        if not ranges:
            self.obstacle_detected = False
            return

        min_dist = min(ranges)
        if min_dist <= self.stop_distance:
            self.obstacle_detected = True
            self.last_obstacle_time = time.time()
        elif self.obstacle_detected and (time.time() - self.last_obstacle_time) > STOP_RELEASE_DELAY:
            self.obstacle_detected = False

    def control_loop(self):
        if not self.running or self.bus is None or not self.control_enabled:
            return

        now = time.time()
        if now - self.last_cmd_time > self.command_timeout:
            linear_cmd = 0.0
            angular_cmd = 0.0
        elif self.obstacle_detected:
            linear_cmd = 0.0
            angular_cmd = 0.0
        else:
            commanded_linear = self.current_linear * (
                self.linear_forward_scale if self.current_linear >= 0 else self.linear_backward_scale
            )
            angular_cmd = self.current_angular * (
                self.angular_left_scale if self.current_angular >= 0 else self.angular_right_scale
            )

            if self.linear_block_active:
                linear_cmd = 0.0
            else:
                adjusted_linear = self._apply_linear_slowdown(self.current_linear, self.current_angular)
                linear_cmd = adjusted_linear * (
                    self.linear_forward_scale if adjusted_linear >= 0 else self.linear_backward_scale
                )
                if abs(angular_cmd) <= self.angular_deadband:
                    angular_cmd = 0.0
                else:
                    limit = self.max_turn_during_drive_at_start if self.in_transition else self.max_turn_during_drive
                    if abs(angular_cmd) > limit:
                        angular_cmd = limit if angular_cmd > 0 else -limit
                    if abs(linear_cmd) >= self.straight_transition_linear_threshold:
                        self.in_transition = False

        self.send_can_command(linear_cmd, angular_cmd)

    def _apply_linear_slowdown(self, linear_value: float, angular_value: float) -> float:
        if linear_value == 0.0:
            return 0.0
        abs_ang = abs(angular_value)
        if abs_ang <= self.angular_resume_threshold:
            return linear_value
        upper = max(self.angular_slowdown_start, self.angular_resume_threshold + 1e-6)
        ratio = min(1.0, max(0.0, (abs_ang - self.angular_resume_threshold) / (upper - self.angular_resume_threshold)))
        scale = 1.0 - ratio * (1.0 - self.linear_slowdown_min_scale)
        return linear_value * max(scale, self.linear_slowdown_min_scale)

    # ------------------------------------------------------------------
    #  CAN 命令发送与反馈
    # ------------------------------------------------------------------
    def send_can_command(self, linear_speed: float, angular_speed: float):
        try:
            # 单位转换：m/s → mm/s，rad/s → 毫弧度/s
            lin_int = int(round(linear_speed * 1000.0))
            ang_int = int(round(angular_speed * 1000.0))

            if lin_int != 0 and abs(lin_int) < self.linear_min_command:
                lin_int = self.linear_min_command if lin_int > 0 else -self.linear_min_command
            if ang_int != 0 and abs(ang_int) < self.angular_min_command:
                ang_int = self.angular_min_command if ang_int > 0 else -self.angular_min_command

            lin_int = max(min(lin_int, 3000), -3000)
            ang_int = max(min(ang_int, 2523), -2523)

            control_data = struct.pack('<hh4x', lin_int, ang_int)
            control_msg = can.Message(arbitration_id=0x111, data=control_data, is_extended_id=False)
            self.bus.send(control_msg)
        except Exception as exc:
            self.get_logger().error(f'发送控制帧失败: {exc}')

    def monitor_feedback(self):
        if self.bus is None:
            return
        self.get_logger().info('开始监听底盘反馈...')
        while self.running and rclpy.ok():
            try:
                msg = self.bus.recv(timeout=0.1)
                if msg and msg.arbitration_id == 0x211 and len(msg.data) >= 4:
                    error_code = msg.data[0]
                    control_mode = msg.data[1]
                    battery_voltage = struct.unpack_from('>H', msg.data, 2)[0] / 10.0
                    mode_str = '待机' if control_mode == 0 else 'CAN控制' if control_mode == 1 else '其他'
                    self.get_logger().debug(
                        f'状态反馈: 错误码=0x{error_code:02X}, 模式={mode_str}, 电压={battery_voltage:.1f}V'
                    )
            except can.CanError:
                continue
            except Exception as exc:
                if self.running:
                    self.get_logger().warning(f'反馈处理异常: {exc}')
                time.sleep(0.1)

    # ------------------------------------------------------------------
    #  清理
    # ------------------------------------------------------------------
    def destroy_node(self):
        self.running = False
        if self.bus is not None and self.control_enabled:
            try:
                stop_data = bytes(8)
                stop_msg = can.Message(arbitration_id=0x111, data=stop_data, is_extended_id=False)
                self.bus.send(stop_msg)
                time.sleep(0.05)
                self.bus.shutdown()
            except Exception as exc:
                self.get_logger().warn(f'关闭 CAN 失败: {exc}')
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ScoutNavMinSpeedControl()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('接收到中断信号，准备退出...')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

