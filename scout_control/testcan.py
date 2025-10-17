#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Scout小车全反馈数据监控程序

功能:
- 监控所有小车反馈的CAN数据
- 解析并显示各种反馈信息（里程计、状态、电池、错误等）
- 提供数据统计和分析功能
- 支持数据记录和导出

使用方法:
1. 确保CAN总线连接正常
2. 运行: python scout_feedback_monitor.py
3. 观察终端输出的所有反馈数据
"""

import can
import struct
import time
import signal
import sys
import json
import csv
from datetime import datetime
from collections import defaultdict

class ScoutFeedbackMonitor:
    def __init__(self):
        self.bus = None
        self.running = True
        self.message_stats = defaultdict(int)
        self.total_messages = 0
        self.start_time = time.time()
        
        # 反馈数据存储
        self.odometry_data = []
        self.status_data = []
        self.battery_data = []
        self.error_data = []
        
        # 最新数据缓存
        self.latest_odometry = None
        self.latest_status = None
        self.latest_battery = None
        self.latest_errors = None
        
        # 设置信号处理器
        signal.signal(signal.SIGINT, self.signal_handler)
        
    def signal_handler(self, sig, frame):
        """处理Ctrl+C信号，优雅退出并保存数据"""
        print("\n\n=== 程序退出统计 ===")
        runtime = time.time() - self.start_time
        print(f"运行时间: {runtime:.1f}秒")
        print(f"总消息数: {self.total_messages}")
        
        print("\n各类型消息统计:")
        for msg_id, count in sorted(self.message_stats.items()):
            msg_type = self.get_message_type_name(msg_id)
            print(f"  {msg_id}: {count}条 ({msg_type})")
        
        # 保存数据到文件
        self.save_data_to_file()
        
        self.running = False
        if self.bus:
            self.bus.shutdown()
        sys.exit(0)
    
    def setup_can_bus(self):
        """设置CAN总线连接"""
        try:
            # 尝试连接真实CAN总线
            self.bus = can.interface.Bus(channel='can0', bustype='socketcan')
            print("✓ CAN总线连接成功 (socketcan)")
            return True
            
        except Exception as e:
            print(f"✗ socketcan连接失败: {str(e)}")
            
            # 尝试虚拟CAN总线
            try:
                self.bus = can.interface.Bus(bustype='virtual')
                print("⚠ 使用虚拟CAN总线进行测试")
                return True
            except Exception as e2:
                print(f"✗ 虚拟CAN连接也失败: {str(e2)}")
                return False
    
    def get_message_type_name(self, can_id):
        """根据CAN ID获取消息类型名称"""
        message_types = {
            0x111: "运动控制指令",
            0x211: "状态反馈",
            0x311: "里程计反馈",
            0x421: "控制模式设置",
            0x511: "系统状态反馈",
            0x611: "电池状态反馈",
            0x711: "错误状态反馈",
            0x811: "传感器数据反馈",
            0x911: "诊断信息反馈"
        }
        return message_types.get(can_id, "未知类型")
    
    def parse_odometry_feedback(self, data, timestamp):
        """解析里程计反馈数据 (0x311)"""
        if len(data) < 8:
            return None
            
        try:
            # 左右轮里程计数据 (signed int32, 单位mm)
            left_odometry = struct.unpack('<i', data[0:4])[0]
            right_odometry = struct.unpack('<i', data[4:8])[0]
            
            odometry_info = {
                'timestamp': timestamp,
                'left_wheel_mm': left_odometry,
                'right_wheel_mm': right_odometry,
                'left_wheel_m': left_odometry / 1000.0,
                'right_wheel_m': right_odometry / 1000.0
            }
            
            # 计算运动增量
            if self.latest_odometry:
                delta_left = left_odometry - self.latest_odometry['left_wheel_mm']
                delta_right = right_odometry - self.latest_odometry['right_wheel_mm']
                
                # 差分驱动模型计算
                wheel_base = 0.498  # Scout轮距 (m)
                delta_distance = (delta_left + delta_right) / 2.0 / 1000.0  # m
                delta_angle = (delta_right - delta_left) / 1000.0 / wheel_base  # rad
                
                odometry_info.update({
                    'delta_left_mm': delta_left,
                    'delta_right_mm': delta_right,
                    'delta_distance_m': delta_distance,
                    'delta_angle_rad': delta_angle,
                    'linear_velocity_ms': delta_distance / 0.02,  # 假设20ms周期
                    'angular_velocity_rads': delta_angle / 0.02
                })
            
            self.latest_odometry = odometry_info
            self.odometry_data.append(odometry_info)
            
            return odometry_info
            
        except Exception as e:
            print(f"✗ 里程计数据解析失败: {e}")
            return None
    
    def parse_status_feedback(self, data, timestamp):
        """解析状态反馈数据 (0x211)"""
        if len(data) < 8:
            return None
            
        try:
            # 根据协议解析状态数据
            linear_velocity = struct.unpack('<h', data[0:2])[0]  # mm/s
            angular_velocity = struct.unpack('<h', data[2:4])[0]  # mrad/s
            
            status_info = {
                'timestamp': timestamp,
                'linear_velocity_mms': linear_velocity,
                'angular_velocity_mrads': angular_velocity,
                'linear_velocity_ms': linear_velocity / 1000.0,
                'angular_velocity_rads': angular_velocity / 1000.0
            }
            
            # 如果有更多字节，解析额外状态
            if len(data) >= 6:
                control_mode = data[4]
                error_code = data[5]
                status_info.update({
                    'control_mode': control_mode,
                    'error_code': error_code
                })
            
            self.latest_status = status_info
            self.status_data.append(status_info)
            
            return status_info
            
        except Exception as e:
            print(f"✗ 状态数据解析失败: {e}")
            return None
    
    def parse_battery_feedback(self, data, timestamp):
        """解析电池状态反馈数据 (0x611)"""
        if len(data) < 4:
            return None
            
        try:
            # 电池电压 (单位可能是0.1V)
            battery_voltage = struct.unpack('<H', data[0:2])[0] / 10.0  # V
            battery_current = struct.unpack('<h', data[2:4])[0] / 100.0  # A
            
            battery_info = {
                'timestamp': timestamp,
                'voltage_v': battery_voltage,
                'current_a': battery_current,
                'power_w': battery_voltage * abs(battery_current)
            }
            
            # 如果有更多字节，解析电池百分比等
            if len(data) >= 6:
                battery_percentage = data[4]
                battery_temp = data[5] - 40  # 温度偏移
                battery_info.update({
                    'percentage': battery_percentage,
                    'temperature_c': battery_temp
                })
            
            self.latest_battery = battery_info
            self.battery_data.append(battery_info)
            
            return battery_info
            
        except Exception as e:
            print(f"✗ 电池数据解析失败: {e}")
            return None
    
    def parse_error_feedback(self, data, timestamp):
        """解析错误状态反馈数据 (0x711)"""
        if len(data) < 2:
            return None
            
        try:
            error_code = struct.unpack('<H', data[0:2])[0]
            
            # 错误代码解析
            error_descriptions = {
                0x0000: "无错误",
                0x0001: "电机1故障",
                0x0002: "电机2故障",
                0x0004: "电机3故障",
                0x0008: "电机4故障",
                0x0010: "电池电压过低",
                0x0020: "电池电压过高",
                0x0040: "温度过高",
                0x0080: "CAN通信错误",
                0x0100: "传感器故障",
                0x0200: "控制器故障"
            }
            
            # 解析多个错误标志
            active_errors = []
            for code, desc in error_descriptions.items():
                if error_code & code:
                    active_errors.append(desc)
            
            error_info = {
                'timestamp': timestamp,
                'error_code': error_code,
                'error_hex': f"0x{error_code:04X}",
                'active_errors': active_errors,
                'error_count': len(active_errors)
            }
            
            self.latest_errors = error_info
            self.error_data.append(error_info)
            
            return error_info
            
        except Exception as e:
            print(f"✗ 错误数据解析失败: {e}")
            return None
    
    def format_can_data(self, data):
        """格式化CAN数据为十六进制字符串"""
        return ' '.join([f'{b:02X}' for b in data])
    
    def display_message(self, message, parsed_data=None):
        """显示CAN消息和解析结果"""
        timestamp = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        can_id = f"0x{message.arbitration_id:03X}"
        data_len = len(message.data)
        data_hex = self.format_can_data(message.data)
        msg_type = self.get_message_type_name(message.arbitration_id)
        
        print(f"{timestamp:<12} {can_id:<8} {data_len:<6} {data_hex:<24} {msg_type}")
        
        # 显示解析结果
        if parsed_data:
            if message.arbitration_id == 0x311:  # 里程计
                print(f"{'':>12} {'':>8} {'':>6} {'':>24} → 左轮:{parsed_data['left_wheel_mm']:>8}mm, 右轮:{parsed_data['right_wheel_mm']:>8}mm")
                if 'delta_distance_m' in parsed_data:
                    print(f"{'':>12} {'':>8} {'':>6} {'':>24} → 增量: 距离{parsed_data['delta_distance_m']:+.3f}m, 角度{parsed_data['delta_angle_rad']:+.3f}rad")
                    print(f"{'':>12} {'':>8} {'':>6} {'':>24} → 速度: 线速{parsed_data['linear_velocity_ms']:+.3f}m/s, 角速{parsed_data['angular_velocity_rads']:+.3f}rad/s")
            
            elif message.arbitration_id == 0x211:  # 状态反馈
                print(f"{'':>12} {'':>8} {'':>6} {'':>24} → 线速度:{parsed_data['linear_velocity_ms']:+.3f}m/s, 角速度:{parsed_data['angular_velocity_rads']:+.3f}rad/s")
                if 'control_mode' in parsed_data:
                    print(f"{'':>12} {'':>8} {'':>6} {'':>24} → 控制模式:{parsed_data['control_mode']}, 错误码:{parsed_data['error_code']}")
            
            elif message.arbitration_id == 0x611:  # 电池状态
                print(f"{'':>12} {'':>8} {'':>6} {'':>24} → 电压:{parsed_data['voltage_v']:.1f}V, 电流:{parsed_data['current_a']:+.2f}A, 功率:{parsed_data['power_w']:.1f}W")
                if 'percentage' in parsed_data:
                    print(f"{'':>12} {'':>8} {'':>6} {'':>24} → 电量:{parsed_data['percentage']}%, 温度:{parsed_data['temperature_c']}°C")
            
            elif message.arbitration_id == 0x711:  # 错误状态
                print(f"{'':>12} {'':>8} {'':>6} {'':>24} → 错误码:{parsed_data['error_hex']}, 错误数:{parsed_data['error_count']}")
                if parsed_data['active_errors']:
                    print(f"{'':>12} {'':>8} {'':>6} {'':>24} → 错误: {', '.join(parsed_data['active_errors'])}")
    
    def monitor_feedback_messages(self):
        """监控所有反馈消息"""
        print("\n=== Scout小车全反馈数据监控 ===")
        print("监控所有反馈类型: 里程计、状态、电池、错误等")
        print("按 Ctrl+C 退出程序并保存数据\n")
        print(f"{'时间':<12} {'ID':<8} {'数据长度':<6} {'数据内容':<24} {'消息类型'}")
        print("-" * 80)
        
        while self.running:
            try:
                # 接收CAN消息
                message = self.bus.recv(timeout=0.1)
                if message is None:
                    continue
                
                self.total_messages += 1
                self.message_stats[f"0x{message.arbitration_id:03X}"] += 1
                
                timestamp = time.time()
                parsed_data = None
                
                # 根据消息类型进行解析
                if message.arbitration_id == 0x311:  # 里程计反馈
                    parsed_data = self.parse_odometry_feedback(message.data, timestamp)
                
                elif message.arbitration_id == 0x211:  # 状态反馈
                    parsed_data = self.parse_status_feedback(message.data, timestamp)
                
                elif message.arbitration_id == 0x611:  # 电池状态反馈
                    parsed_data = self.parse_battery_feedback(message.data, timestamp)
                
                elif message.arbitration_id == 0x711:  # 错误状态反馈
                    parsed_data = self.parse_error_feedback(message.data, timestamp)
                
                # 显示消息
                self.display_message(message, parsed_data)
                
                # 每100条消息显示一次统计
                if self.total_messages % 100 == 0:
                    self.display_statistics()
                
            except Exception as e:
                if "timeout" not in str(e).lower():
                    print(f"✗ CAN消息接收异常: {str(e)}")
                    time.sleep(0.1)
    
    def display_statistics(self):
        """显示实时统计信息"""
        runtime = time.time() - self.start_time
        msg_rate = self.total_messages / runtime if runtime > 0 else 0
        
        print(f"\n--- 实时统计 (运行{runtime:.1f}s) ---")
        print(f"总消息: {self.total_messages}条 (平均{msg_rate:.1f}条/秒)")
        print(f"里程计: {len(self.odometry_data)}条, 状态: {len(self.status_data)}条, 电池: {len(self.battery_data)}条, 错误: {len(self.error_data)}条")
        
        # 显示最新数据摘要
        if self.latest_odometry:
            print(f"最新里程计: 左轮{self.latest_odometry['left_wheel_m']:.3f}m, 右轮{self.latest_odometry['right_wheel_m']:.3f}m")
        
        if self.latest_status:
            print(f"最新状态: 线速{self.latest_status['linear_velocity_ms']:.3f}m/s, 角速{self.latest_status['angular_velocity_rads']:.3f}rad/s")
        
        if self.latest_battery:
            print(f"最新电池: {self.latest_battery['voltage_v']:.1f}V, {self.latest_battery['current_a']:+.2f}A")
        
        if self.latest_errors and self.latest_errors['error_count'] > 0:
            print(f"最新错误: {', '.join(self.latest_errors['active_errors'])}")
        
        print()
    
    def save_data_to_file(self):
        """保存数据到文件"""
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        
        # 保存里程计数据
        if self.odometry_data:
            filename = f"scout_odometry_{timestamp}.csv"
            with open(filename, 'w', newline='', encoding='utf-8') as f:
                if self.odometry_data:
                    writer = csv.DictWriter(f, fieldnames=self.odometry_data[0].keys())
                    writer.writeheader()
                    writer.writerows(self.odometry_data)
            print(f"里程计数据已保存到: {filename}")
        
        # 保存状态数据
        if self.status_data:
            filename = f"scout_status_{timestamp}.csv"
            with open(filename, 'w', newline='', encoding='utf-8') as f:
                writer = csv.DictWriter(f, fieldnames=self.status_data[0].keys())
                writer.writeheader()
                writer.writerows(self.status_data)
            print(f"状态数据已保存到: {filename}")
        
        # 保存电池数据
        if self.battery_data:
            filename = f"scout_battery_{timestamp}.csv"
            with open(filename, 'w', newline='', encoding='utf-8') as f:
                writer = csv.DictWriter(f, fieldnames=self.battery_data[0].keys())
                writer.writeheader()
                writer.writerows(self.battery_data)
            print(f"电池数据已保存到: {filename}")
        
        # 保存错误数据
        if self.error_data:
            filename = f"scout_errors_{timestamp}.csv"
            with open(filename, 'w', newline='', encoding='utf-8') as f:
                writer = csv.DictWriter(f, fieldnames=self.error_data[0].keys())
                writer.writeheader()
                writer.writerows(self.error_data)
            print(f"错误数据已保存到: {filename}")
        
        # 保存统计摘要
        summary = {
            'runtime_seconds': time.time() - self.start_time,
            'total_messages': self.total_messages,
            'message_stats': dict(self.message_stats),
            'data_counts': {
                'odometry': len(self.odometry_data),
                'status': len(self.status_data),
                'battery': len(self.battery_data),
                'errors': len(self.error_data)
            }
        }
        
        filename = f"scout_summary_{timestamp}.json"
        with open(filename, 'w', encoding='utf-8') as f:
            json.dump(summary, f, indent=2, ensure_ascii=False)
        print(f"监控摘要已保存到: {filename}")
    
    def run(self):
        """运行监控程序"""
        print("=== Scout小车全反馈数据监控程序 ===")
        print("功能: 监控并解析所有类型的反馈数据")
        print("支持: 里程计、状态、电池、错误等多种反馈类型")
        
        if not self.setup_can_bus():
            print("✗ CAN总线连接失败，程序退出")
            return
        
        try:
            self.monitor_feedback_messages()
        except KeyboardInterrupt:
            self.signal_handler(None, None)
        except Exception as e:
            print(f"\n✗ 程序运行异常: {str(e)}")
        finally:
            if self.bus:
                self.bus.shutdown()

def main():
    monitor = ScoutFeedbackMonitor()
    monitor.run()

if __name__ == '__main__':
    main()
