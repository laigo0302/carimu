#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Scout Mini ROS2 底盘节点实现。

功能：
- 订阅 `/cmd_vel` 并转换为底盘 CAN 控制帧
- 监听底盘反馈，发布 `/odom` 里程计与 TF
- 支持差分与全向（lateral）模式，以及仿真/被动模式
"""

import math
import struct
import threading
import time

import can
import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.logging import LoggingSeverity
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import TransformBroadcaster

class ScoutBaseNode(Node):
    def __init__(self):
        super().__init__('scout_base_node')

        # 工具函数
        def _normalize_bool(value, default=False):
            if isinstance(value, bool):
                return value
            if isinstance(value, str):
                return value.strip().lower() in ('true', '1', 'yes', 'y')
            if isinstance(value, (int, float)):
                return bool(value)
            return default

        def _get_bool_param(name, default=False):
            param = self.declare_parameter(name, default)
            return _normalize_bool(param.value, default)

        def _get_float_param(name, default):
            param = self.declare_parameter(name, default)
            try:
                return float(param.value)
            except (TypeError, ValueError):
                return default

        def _get_int_param(name, default):
            param = self.declare_parameter(name, default)
            try:
                return int(param.value)
            except (TypeError, ValueError):
                return default
        
        # 初始化变量
        self.current_linear = 0.0
        self.current_angular = 0.0
        self.current_lateral = 0.0
        self.last_cmd_time = time.time()
        self.control_enabled = False
        self.running = True

        # 线程锁
        self.command_lock = threading.Lock()
        self.state_lock = threading.Lock()
        
        # 里程计变量
        self.pose_x = 0.0
        self.pose_y = 0.0
        self.pose_theta = 0.0
        now = time.time()
        self.last_feedback_time = now
        self.last_sim_time = now
        self.last_odom_publish_time = now
        
        # 轮子参数（根据Scout机器人规格）
        # Scout Mini尺寸: 612mm x 580mm x 245mm
        self.wheel_base = _get_float_param('wheel_base', 0.48)
        self.wheel_radius = _get_float_param('wheel_radius', 0.083)
        self.odom_angular_scale = _get_float_param('odom_angular_scale', 1.0)
        self.odom_linear_scale = _get_float_param('odom_linear_scale', 1.0)
        self.use_lateral_feedback = _get_bool_param('enable_lateral_velocity', False)
        self.get_logger().info(
            '里程计标定参数: wheel_base=%.3f m, wheel_radius=%.3f m, '
            'odom_linear_scale=%.6f, odom_angular_scale=%.6f, lateral_feedback=%s'
            % (self.wheel_base, self.wheel_radius,
               self.odom_linear_scale, self.odom_angular_scale,
               'ON' if self.use_lateral_feedback else 'OFF')
        )

        # 模式参数
        self.passive_mode = _get_bool_param('passive_mode', False)
        self.is_scout_mini = _get_bool_param('is_scout_mini', True)
        self.is_scout_omni = _get_bool_param('is_scout_omni', False)
        self.simulated_robot = _get_bool_param('simulated_robot', False)
        self.ctrl_timeout = _get_float_param('command_timeout', 0.5)
        self.control_rate = _get_float_param('control_rate', 20.0)
        self.odom_publish_rate = _get_float_param('odom_publish_rate', 50.0)
        self.port_name = self.declare_parameter('port_name', 'can0').value
        self.can_bustype = self.declare_parameter('can_bustype', 'socketcan').value
        self.odom_frame = self.declare_parameter('odom_frame', 'odom').value
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        self.odom_topic_name = self.declare_parameter('odom_topic_name', '/odom').value
        self.pub_tf = _get_bool_param('pub_tf', True)
        self.max_linear_speed = _get_float_param('max_linear_speed', 1.5)
        self.max_angular_speed = _get_float_param('max_angular_speed', 1.5)
        self.max_lateral_speed = _get_float_param('max_lateral_speed', 1.0)
        self.straight_line_mode = _get_bool_param('straight_line_mode', False)
        straight_speed_default = min(self.max_linear_speed, 0.01)
        self.straight_linear_speed = abs(_get_float_param('straight_linear_speed', straight_speed_default))
        self.straight_heading_kp = _get_float_param('straight_heading_kp', 0.6)
        self.straight_heading_deadband = abs(_get_float_param('straight_heading_deadband', 0.001))
        self.straight_max_correction = abs(_get_float_param('straight_max_correction', 0.08))
        self.straight_rotation_threshold = abs(_get_float_param('straight_rotation_threshold', 0.02))
        self.straight_pause_duration = _get_float_param('straight_pause_duration', 2.0)
        self.straight_linear_threshold = abs(_get_float_param('straight_linear_threshold', 0.002))
        self.get_logger().info(
            '底盘配置: mode=%s, mini=%s, omni=%s, simulated=%s, port=%s, bustype=%s'
            % ('被动' if self.passive_mode else '主动',
               '是' if self.is_scout_mini else '否',
               '是' if self.is_scout_omni else '否',
               '是' if self.simulated_robot else '否',
               self.port_name,
               self.can_bustype)
        )
        
        # 上次里程计数据
        self.last_left_odometry = 0
        self.last_right_odometry = 0
        self.last_lateral_odometry = 0
        self.odometry_initialized = False
        
        # 速度反馈变量
        self.actual_linear = 0.0
        self.actual_angular = 0.0
        self.actual_lateral = 0.0
        self.desired_heading = None
        self.motion_phase = 'idle'
        self.pause_until = None
        
        # 新增：方向性校正与最小指令阈值（用于解决前后/左右不一致和静摩擦死区）
        self.linear_forward_scale = _get_float_param('linear_forward_scale', 1.0)
        self.linear_backward_scale = _get_float_param('linear_backward_scale', 2.0)
        self.angular_left_scale = _get_float_param('angular_left_scale', 1.0)
        self.angular_right_scale = _get_float_param('angular_right_scale', 2.0)
        self.lateral_scale = _get_float_param('lateral_scale', 1.0)
        # 最小指令（CAN整型单位）当非零但过小时，强制提升到该阈值以克服静摩擦
        self.linear_min_command = _get_int_param('linear_min_command', 1)
        self.angular_min_command = _get_int_param('angular_min_command', 1)
        self.lateral_min_command = _get_int_param('lateral_min_command', 2)
        self.get_logger().info(
            '方向/死区校正: LF=%.3f, LB=%.3f, AL=%.3f, AR=%.3f, LAT=%.3f; 阈值: linear=%d, angular=%d, lateral=%d'
            % (self.linear_forward_scale, self.linear_backward_scale,
               self.angular_left_scale, self.angular_right_scale, self.lateral_scale,
               self.linear_min_command, self.angular_min_command, self.lateral_min_command)
        )
        if self.straight_line_mode:
            self.get_logger().info(
                '直行模式启用: speed<=%.3f m/s, heading_kp=%.3f, deadband=%.3f rad, max_corr=%.3f rad/s, rotate_threshold=%.3f rad, pause=%.1fs'
                % (self.straight_linear_speed, self.straight_heading_kp,
                   self.straight_heading_deadband, self.straight_max_correction,
                   self.straight_rotation_threshold, self.straight_pause_duration)
        )
        
        # QoS配置
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        
        # 创建订阅者
        self.cmd_vel_sub = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            qos_profile
        )
        
        # 创建发布者
        self.odom_pub = self.create_publisher(Odometry, self.odom_topic_name, qos_profile)
        
        # TF广播器
        self.tf_broadcaster = TransformBroadcaster(self)
        
        # 设置CAN总线
        self.bus = None
        if not self.simulated_robot:
            self.setup_can_bus()
        else:
            self.get_logger().info('仿真模式：无需建立 CAN 连接，将直接使用指令积分里程计')
        
        # 启动控制循环线程
        if not self.simulated_robot:
            self.control_thread = threading.Thread(target=self.control_loop, name='scout_control_loop')
            self.control_thread.daemon = True
            self.control_thread.start()
        
            self.feedback_thread = threading.Thread(target=self.monitor_feedback, name='scout_feedback_loop')
            self.feedback_thread.daemon = True
            self.feedback_thread.start()
        else:
            self.get_logger().info('仿真模式：禁用 CAN 控制/反馈线程，使用定时器更新状态')

        odom_period = 1.0 / max(self.odom_publish_rate, 1.0)
        self.odom_timer = self.create_timer(odom_period, self.publish_odometry)
        
        if self.simulated_robot:
            sim_period = 1.0 / max(self.control_rate, 1.0)
            self.sim_cmd_timer = self.create_timer(sim_period, self.update_simulation_state)
        
        self.get_logger().info('Scout Base Node 已启动，等待/cmd_vel指令...')
        self.get_logger().info('速度设置: teleop显示speed=1.0->实际1.0m/s, turn=1.0->实际1.0rad/s')
        self.get_logger().info('CAN数据转换: 速度命令按2倍比例映射为整型控制指令')
        self.get_logger().info('如需调整速度，请使用teleop_twist_keyboard的q/z键增减速度')
        self.get_logger().info('速度限制: 线速度±1.5m/s, 角速度±1.5rad/s')
        self.get_logger().info('里程计发布频率: 50Hz, 控制频率: 20Hz')

    def setup_can_bus(self):
        """设置CAN总线连接"""
        try:
            # 尝试连接CAN总线
            self.bus = can.interface.Bus(channel=self.port_name, bustype=self.can_bustype)
            self.get_logger().info('CAN总线连接成功')
            
            # 启用控制模式（被动模式下不启用）
            if not self.passive_mode:
                self.enable_control_mode()
            else:
                self.get_logger().info('被动模式：不发送控制模式启用帧(0x421)，仅监听反馈')
            
        except Exception as exc:
            self.get_logger().error('CAN总线连接失败: %s' % exc)
            try:
                self.bus = can.interface.Bus(bustype='virtual')
                self.get_logger().warn('使用虚拟CAN总线进行测试')
            except Exception as virtual_exc:
                self.bus = None
                self.get_logger().error('无法建立CAN连接: %s' % virtual_exc)
    
    def enable_control_mode(self):
        """启用CAN控制模式"""
        if self.bus is None:
            return
            
        try:
            # 发送控制模式启用帧
            control_mode_data = struct.pack('<B7x', 0x01)
            control_mode_msg = can.Message(
                arbitration_id=0x421,
                data=control_mode_data,
                is_extended_id=False
            )
            self.bus.send(control_mode_msg)
            self.control_enabled = True
            self.get_logger().info('CAN控制模式已启用')
            
        except Exception as e:
            self.get_logger().error(f'启用控制模式失败: {str(e)}')
    
    def cmd_vel_callback(self, msg):
        """处理/cmd_vel话题消息"""
        with self.command_lock:
            self.current_linear = float(msg.linear.x)
            self.current_angular = float(msg.angular.z)
            self.current_lateral = float(msg.linear.y)
            self.last_cmd_time = time.time()

            # 限制速度范围
            self.current_linear = max(min(self.current_linear, self.max_linear_speed), -self.max_linear_speed)
            self.current_angular = max(min(self.current_angular, self.max_angular_speed), -self.max_angular_speed)
            if self.is_scout_omni:
                self.current_lateral = max(min(self.current_lateral, self.max_lateral_speed), -self.max_lateral_speed)
            else:
                self.current_lateral = 0.0

            if self.straight_line_mode:
                self.current_linear = min(max(self.current_linear, -self.straight_linear_speed), self.straight_linear_speed)
                self.current_angular = 0.0
                self.current_lateral = 0.0
                if abs(self.current_linear) > 1e-3:
                    with self.state_lock:
                        self.desired_heading = self.pose_theta
                        self.motion_phase = 'rotating'

        self.get_logger().debug(
            'cmd_vel: raw=(%.3f, %.3f, %.3f) -> clamped=(%.3f, %.3f, %.3f)'
            % (msg.linear.x, msg.angular.z, msg.linear.y,
               self.current_linear, self.current_angular, self.current_lateral)
        )
    
    def control_loop(self):
        """主控制循环 - 发送运动控制帧"""
        sleep_dt = 1.0 / max(self.control_rate, 1.0)
        while self.running and rclpy.ok():
            try:
                with self.command_lock:
                    if time.time() - self.last_cmd_time > self.ctrl_timeout:
                        linear_speed = 0.0
                        angular_speed = 0.0
                        lateral_speed = 0.0
                        self.motion_phase = 'idle'
                        self.pause_until = None
                    else:
                        linear_speed = self.current_linear
                        angular_speed = self.current_angular
                        lateral_speed = self.current_lateral

                        if self.straight_line_mode:
                            now = time.time()
                            if self.pause_until and now < self.pause_until:
                                linear_speed = 0.0
                                angular_speed = 0.0
                                lateral_speed = 0.0
                            else:
                                self.pause_until = None
                                with self.state_lock:
                                    if self.desired_heading is None:
                                        self.desired_heading = self.pose_theta
                                    heading_error = self.desired_heading - self.pose_theta
                                    heading_error = math.atan2(math.sin(heading_error), math.cos(heading_error))

                                if self.motion_phase == 'rotating':
                                    if abs(heading_error) > self.straight_heading_deadband:
                                        angular_speed = max(min(self.straight_heading_kp * heading_error,
                                                                self.straight_max_correction),
                                                            -self.straight_max_correction)
                                        linear_speed = 0.0
                                    else:
                                        angular_speed = 0.0
                                        linear_speed = 0.0
                                        lateral_speed = 0.0
                                        self.motion_phase = 'pause_after_rotation'
                                        self.pause_until = now + self.straight_pause_duration
                                elif self.motion_phase == 'pause_after_rotation':
                                    linear_speed = 0.0
                                    angular_speed = 0.0
                                    lateral_speed = 0.0
                                    self.motion_phase = 'straight'
                                    self.pause_until = now + self.straight_pause_duration
                                elif self.motion_phase == 'straight':
                                    if self.pause_until and now < self.pause_until:
                                        linear_speed = 0.0
                                        angular_speed = 0.0
                                        lateral_speed = 0.0
                                    else:
                                        self.pause_until = None
                                        angular_speed = max(min(self.straight_heading_kp * heading_error,
                                                                self.straight_max_correction),
                                                            -self.straight_max_correction) if abs(heading_error) > self.straight_heading_deadband else 0.0
                                        linear_speed = max(min(linear_speed, self.straight_linear_speed), -self.straight_linear_speed)
                                        lateral_speed = 0.0
                                        if abs(self.current_linear) < self.straight_linear_threshold:
                                            self.motion_phase = 'pause_after_straight'
                                            self.pause_until = now + self.straight_pause_duration
                                elif self.motion_phase == 'pause_after_straight':
                                    linear_speed = 0.0
                                    angular_speed = 0.0
                                    lateral_speed = 0.0
                                    if abs(self.current_linear) > self.straight_linear_threshold:
                                        self.motion_phase = 'rotating'
                                        with self.state_lock:
                                            self.desired_heading = self.pose_theta
                                    elif self.pause_until and now >= self.pause_until:
                                        self.pause_until = None
                                        self.motion_phase = 'idle'
                                else:
                                    self.motion_phase = 'rotating'

                if not self.passive_mode:
                    self.send_can_command(linear_speed, angular_speed, lateral_speed)
                
                time.sleep(sleep_dt)
                
            except Exception as exc:
                self.get_logger().error('控制循环异常: %s' % exc)
                time.sleep(0.1)
    
    def send_can_command(self, linear_speed, angular_speed, lateral_speed=0.0):
        """发送CAN控制指令"""
        if self.bus is None or not self.control_enabled:
            return
            
        try:
            # 先应用方向性校正（解决前/后、左/右不一致）
            lin_cmd = linear_speed * (self.linear_forward_scale if linear_speed >= 0.0 else self.linear_backward_scale)
            ang_cmd = angular_speed * (self.angular_left_scale if angular_speed >= 0.0 else self.angular_right_scale)
            lat_cmd = lateral_speed * self.lateral_scale

            # 单位转换与缩放到CAN整型（保持原有“约等于*2”的比例，避免一次性改动过大）
            lin_int = int(round(lin_cmd * 2))
            ang_int = int(round(ang_cmd * 2))
            lat_int = int(round(lat_cmd * 2))

            # 对称的最小指令阈值：当非零但幅值过小，强制到该阈值以克服静摩擦
            if lin_int != 0 and abs(lin_int) < self.linear_min_command:
                lin_int = self.linear_min_command if lin_int > 0 else -self.linear_min_command
            if ang_int != 0 and abs(ang_int) < self.angular_min_command:
                ang_int = self.angular_min_command if ang_int > 0 else -self.angular_min_command
            if self.is_scout_omni and lat_int != 0 and abs(lat_int) < self.lateral_min_command:
                lat_int = self.lateral_min_command if lat_int > 0 else -self.lateral_min_command

            # 限制范围（保持与原逻辑一致）
            lin_int = max(min(lin_int, 3), -3)
            ang_int = max(min(ang_int, 3), -3)
            if self.is_scout_omni:
                lat_int = max(min(lat_int, 3), -3)
            else:
                lat_int = 0
            
            # 构建CAN数据帧（与官方协议保持一致）
            if self.is_scout_omni:
                control_data = struct.pack('<hhh2x', int(lin_int), int(lat_int), int(ang_int))
            else:
                control_data = struct.pack('<hh4x', int(lin_int), int(ang_int))
            
            # 发送控制帧
            control_msg = can.Message(
                arbitration_id=0x111,
                data=control_data,
                is_extended_id=False
            )
            self.bus.send(control_msg)
            
            if self.get_logger().is_enabled_for(rclpy.logging.LoggingSeverity.DEBUG):
                if self.is_scout_omni:
                    self.get_logger().debug(
                        '发送CAN指令: 原始(%.3f, %.3f, %.3f) -> 校正(%.3f, %.3f, %.3f) -> CAN(%d, %d, %d)'
                        % (linear_speed, angular_speed, lateral_speed,
                           lin_cmd, ang_cmd, lat_cmd,
                           lin_int, lat_int, ang_int)
                    )
                else:
                    self.get_logger().debug(
                        '发送CAN指令: 原始(%.3f, %.3f) -> 校正(%.3f, %.3f) -> CAN(%d, %d)'
                        % (linear_speed, angular_speed, lin_cmd, ang_cmd, lin_int, ang_int)
                    )
            
        except Exception as exc:
            self.get_logger().error('发送CAN指令失败: %s' % exc)
    
    def monitor_feedback(self):
        """监听CAN总线反馈"""
        while self.running and rclpy.ok():
            try:
                if self.bus is None:
                    time.sleep(0.1)
                    continue
                    
                message = self.bus.recv(timeout=0.1)
                if message is None:
                    continue
                
                if message.arbitration_id in (0x311, 0x321) and len(message.data) >= 8:
                    left_odometry = struct.unpack('>i', message.data[0:4])[0]
                    right_odometry = struct.unpack('>i', message.data[4:8])[0]
                    lateral_odometry = None
                    if message.arbitration_id == 0x321 and len(message.data) >= 12:
                        lateral_odometry = struct.unpack('>i', message.data[8:12])[0]

                    self.process_odometry_feedback(left_odometry, right_odometry, lateral_odometry)

                    self.get_logger().debug(
                        '里程计反馈: left=%dmm, right=%dmm%s'
                        % (left_odometry, right_odometry,
                           f', lateral={lateral_odometry}mm' if lateral_odometry is not None else '')
                    )

                elif message.arbitration_id in (0x211, 0x221) and len(message.data) >= 8:
                    linear_fb, angular_fb = struct.unpack('<hh', message.data[:4])
                    lateral_fb = 0
                    if message.arbitration_id == 0x221 and len(message.data) >= 6:
                        lateral_fb = struct.unpack('<h', message.data[4:6])[0]

                    with self.state_lock:
                        self.actual_linear = linear_fb / 1000.0
                        self.actual_angular = angular_fb / 1000.0
                        if self.use_lateral_feedback:
                            self.actual_lateral = lateral_fb / 1000.0

                    self.get_logger().debug(
                        '速度反馈: linear=%.3f, angular=%.3f%s'
                        % (self.actual_linear, self.actual_angular,
                           f', lateral={self.actual_lateral:.3f}' if self.use_lateral_feedback else '')
                    )
                
            except Exception as e:
                if "timeout" not in str(e).lower():
                    self.get_logger().error(f'CAN反馈监听异常: {str(e)}')
                time.sleep(0.1)
    
    def process_odometry_feedback(self, left_odometry, right_odometry, lateral_odometry=None):
        """处理里程计反馈数据，基于差分驱动模型计算位置和速度"""
        with self.state_lock:
            if not self.odometry_initialized:
                self.last_left_odometry = left_odometry
                self.last_right_odometry = right_odometry
                if lateral_odometry is not None:
                    self.last_lateral_odometry = lateral_odometry
                self.odometry_initialized = True
                self.get_logger().info(
                    '里程计初始化: 左=%dmm, 右=%dmm%s'
                    % (left_odometry, right_odometry,
                       f', 横向={lateral_odometry}mm' if lateral_odometry is not None else '')
                )
                return

            delta_left_mm = left_odometry - self.last_left_odometry
            delta_right_mm = right_odometry - self.last_right_odometry
            delta_lateral_mm = 0 if lateral_odometry is None else lateral_odometry - self.last_lateral_odometry

            for attr in ('delta_left_mm', 'delta_right_mm', 'delta_lateral_mm'):
                val = locals()[attr]
                if val > 2**30:
                    locals()[attr] = val - 2**32
                elif val < -2**30:
                    locals()[attr] = val + 2**32
            delta_left_mm = locals()['delta_left_mm']
            delta_right_mm = locals()['delta_right_mm']
            delta_lateral_mm = locals()['delta_lateral_mm']

            if any(abs(v) > 10000 for v in (delta_left_mm, delta_right_mm)):
                self.get_logger().warn(
                    '里程计数据异常，重置里程计: 左=%dmm, 右=%dmm'
                    % (delta_left_mm, delta_right_mm)
                )
                self.last_left_odometry = left_odometry
                self.last_right_odometry = right_odometry
                if lateral_odometry is not None:
                    self.last_lateral_odometry = lateral_odometry
                return

            delta_left = delta_left_mm / 1000.0 * self.odom_linear_scale
            delta_right = delta_right_mm / 1000.0 * self.odom_linear_scale
            delta_lateral = delta_lateral_mm / 1000.0 * self.odom_linear_scale

            self.last_left_odometry = left_odometry
            self.last_right_odometry = right_odometry
            if lateral_odometry is not None:
                self.last_lateral_odometry = lateral_odometry

            delta_distance = (delta_left + delta_right) / 2.0
            delta_theta = (delta_right - delta_left) / self.wheel_base
            delta_theta *= self.odom_angular_scale

            if self.is_scout_omni and lateral_odometry is not None:
                delta_x_local = delta_distance
                delta_y_local = delta_lateral
            else:
                delta_x_local = delta_distance
                delta_y_local = 0.0

            delta_x_world = delta_x_local * math.cos(self.pose_theta) - delta_y_local * math.sin(self.pose_theta)
            delta_y_world = delta_x_local * math.sin(self.pose_theta) + delta_y_local * math.cos(self.pose_theta)

            self.pose_x += delta_x_world
            self.pose_y += delta_y_world
            self.pose_theta = math.atan2(
                math.sin(self.pose_theta + delta_theta),
                math.cos(self.pose_theta + delta_theta)
            )

        current_time = time.time()
        dt = current_time - self.last_feedback_time
        if dt > 0:
            self.actual_linear = delta_distance / dt
            self.actual_angular = delta_theta / dt
            if self.is_scout_omni and lateral_odometry is not None:
                self.actual_lateral = delta_lateral / dt
        self.last_feedback_time = current_time

        self.get_logger().debug(
            '里程计: ΔL=%.3fmm, ΔR=%.3fmm, ΔLat=%.3fmm -> Δx=%.4fm, Δy=%.4fm, Δθ=%.3f°'
            % (delta_left_mm, delta_right_mm, delta_lateral_mm,
               delta_x_world, delta_y_world, math.degrees(delta_theta))
        )
    
    def publish_odometry(self):
        """发布里程计信息和TF变换"""
        with self.state_lock:
            now = self.get_clock().now().to_msg()
            pose_x = self.pose_x
            pose_y = self.pose_y
            pose_theta = self.pose_theta
            linear_vel = self.actual_linear
            angular_vel = self.actual_angular
            lateral_vel = self.actual_lateral if self.use_lateral_feedback else 0.0
        
        # 创建里程计消息
        odom_msg = Odometry()
        odom_msg.header.stamp = now
        odom_msg.header.frame_id = self.odom_frame
        odom_msg.child_frame_id = self.base_frame
        
        # 设置位置
        odom_msg.pose.pose.position.x = pose_x
        odom_msg.pose.pose.position.y = pose_y
        odom_msg.pose.pose.position.z = 0.0
        
        # 设置姿态（四元数）
        odom_msg.pose.pose.orientation.x = 0.0
        odom_msg.pose.pose.orientation.y = 0.0
        odom_msg.pose.pose.orientation.z = math.sin(pose_theta / 2.0)
        odom_msg.pose.pose.orientation.w = math.cos(pose_theta / 2.0)
        
        # 设置速度（与官方实现保持一致）
        odom_msg.twist.twist.linear.x = linear_vel
        odom_msg.twist.twist.linear.y = lateral_vel
        odom_msg.twist.twist.angular.z = angular_vel
        
        # 添加调试信息以验证速度一致性
        self.get_logger().debug(
            '发布里程计: pos=(%.3f, %.3f), vel=(%.3f, %.3f, %.3f)'
            % (pose_x, pose_y, linear_vel, lateral_vel, angular_vel)
        )
        
        # 设置协方差（简单估计）
        odom_msg.pose.covariance[0] = 0.1  # x
        odom_msg.pose.covariance[7] = 0.1  # y
        odom_msg.pose.covariance[35] = 0.1  # theta
        
        odom_msg.twist.covariance[0] = 0.1  # vx
        odom_msg.twist.covariance[35] = 0.1  # vtheta
        
        # 发布里程计
        self.odom_pub.publish(odom_msg)
        
        # 发布TF变换
        self.publish_tf_transform()
    
    def publish_tf_transform(self):
        """发布TF变换"""
        if not self.pub_tf:
            return

        with self.state_lock:
            transform = TransformStamped()
            transform.header.stamp = self.get_clock().now().to_msg()
            transform.header.frame_id = self.odom_frame
            transform.child_frame_id = self.base_frame

            transform.transform.translation.x = self.pose_x
            transform.transform.translation.y = self.pose_y
            transform.transform.translation.z = 0.0

            transform.transform.rotation.x = 0.0
            transform.transform.rotation.y = 0.0
            transform.transform.rotation.z = math.sin(self.pose_theta / 2.0)
            transform.transform.rotation.w = math.cos(self.pose_theta / 2.0)

        self.tf_broadcaster.sendTransform(transform)
    
    def destroy_node(self):
        """节点销毁时的清理工作"""
        self.running = False
        if getattr(self, 'sim_cmd_timer', None) is not None:
            self.sim_cmd_timer.cancel()
        if getattr(self, 'odom_timer', None) is not None:
            self.odom_timer.cancel()

        if getattr(self, 'control_thread', None):
            self.control_thread.join(timeout=1.0)
        if getattr(self, 'feedback_thread', None):
            self.feedback_thread.join(timeout=1.0)

        if getattr(self, 'bus', None):
            try:
                self.send_can_command(0.0, 0.0, 0.0)
                time.sleep(0.1)
                self.bus.shutdown()
            except Exception as exc:
                self.get_logger().warn('关闭 CAN 失败: %s' % exc)
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    
    try:
        node = ScoutBaseNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        print('\n键盘中断，节点关闭')
    except Exception as e:
        print(f'\n节点运行异常: {str(e)}')
    finally:
        if 'node' in locals():
            node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

