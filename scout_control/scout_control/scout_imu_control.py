#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""SCOUT MINI IMU数据监听与姿态监控程序

IMU数据显示:
- 显示实时的加速度计和陀螺仪数据
- CAN ID 0x251: 加速度计数据 (X/Y/Z轴，单位: m/s²)
- CAN ID 0x252: 陀螺仪数据 (X/Y/Z轴，单位: rad/s)

姿态监控:
- 横滚角(Roll): 小车左右倾斜角度
- 俯仰角(Pitch): 小车前后倾斜角度
- 偏航角速度(Yaw Rate): 小车转向角速度

控制说明:
h : 切换IMU数据显示开关
a : 切换姿态数据显示开关
q : 退出程序
CTRL-C : 退出程序
"""

import can
import struct
import time
import threading
import sys
import signal
import math

class ScoutMiniIMUMonitor:
    def __init__(self):
        print("===== SCOUT MINI IMU数据监听与姿态监控程序 =====")
        
        # 初始化变量
        self.running = True
        
        # IMU数据变量
        self.imu_data = {
            'accel_x': 0.0,  # 加速度 X轴 (m/s²)
            'accel_y': 0.0,  # 加速度 Y轴 (m/s²)
            'accel_z': 0.0,  # 加速度 Z轴 (m/s²)
            'gyro_x': 0.0,   # 角速度 X轴 (rad/s)
            'gyro_y': 0.0,   # 角速度 Y轴 (rad/s)
            'gyro_z': 0.0,   # 角速度 Z轴 (rad/s)
            'timestamp': 0.0  # 时间戳
        }
        
        # 姿态数据变量
        self.attitude_data = {
            'roll': 0.0,     # 横滚角 (度)
            'pitch': 0.0,    # 俯仰角 (度)
            'yaw': 0.0       # 偏航角 (度)
        }
        
        self.imu_enabled = True  # IMU数据显示开关
        self.attitude_enabled = True  # 姿态数据显示开关
        
        # 设置CAN总线
        self.setup_can_bus()
        
        # 启动IMU监听线程
        self.imu_thread = threading.Thread(target=self.monitor_imu)
        self.imu_thread.daemon = True
        self.imu_thread.start()
        
        # 设置信号处理
        signal.signal(signal.SIGINT, self.signal_handler)
        
        print("IMU监听与姿态监控程序初始化完成...")

    def setup_can_bus(self):
        """配置CAN总线接口"""
        try:
            self.bus = can.interface.Bus(
                channel='can0',
                bustype='socketcan',
                bitrate=500000
            )
            print("CAN总线初始化成功: can0")
        except Exception as e:
            print(f"CAN初始化失败: {str(e)}")
            print("请尝试以下步骤:")
            print("1. 检查物理连接是否正确")
            print("2. 设置CAN接口: sudo ip link set can0 up type can bitrate 500000")
            print("3. 添加用户权限: sudo usermod -a -G dialout $USER && newgrp dialout")
            raise

    def monitor_imu(self):
        """监听IMU数据"""
        print("开始监听IMU数据...")
        while self.running:
            try:
                # 接收CAN消息
                msg = self.bus.recv(timeout=0.1)
                
                if msg:
                    # IMU加速度计数据帧 (ID 0x251)
                    if msg.arbitration_id == 0x251:
                        if len(msg.data) >= 6:
                            # 解析加速度计数据 (假设为16位有符号整数，单位转换为m/s²)
                            accel_x_raw, accel_y_raw, accel_z_raw = struct.unpack_from('<hhh', msg.data, 0)
                            self.imu_data['accel_x'] = accel_x_raw / 1000.0  # 转换为m/s²
                            self.imu_data['accel_y'] = accel_y_raw / 1000.0
                            self.imu_data['accel_z'] = accel_z_raw / 1000.0
                            self.imu_data['timestamp'] = time.time()
                    
                    # IMU陀螺仪数据帧 (ID 0x252)
                    elif msg.arbitration_id == 0x252:
                        if len(msg.data) >= 6:
                            # 解析陀螺仪数据 (假设为16位有符号整数，单位转换为rad/s)
                            gyro_x_raw, gyro_y_raw, gyro_z_raw = struct.unpack_from('<hhh', msg.data, 0)
                            self.imu_data['gyro_x'] = gyro_x_raw / 1000.0  # 转换为rad/s
                            self.imu_data['gyro_y'] = gyro_y_raw / 1000.0
                            self.imu_data['gyro_z'] = gyro_z_raw / 1000.0
                            self.imu_data['timestamp'] = time.time()
                            
                            # 更新姿态数据
                            self.calculate_attitude()
            
            except can.CanError:
                pass
            except Exception as e:
                if self.running:
                    print(f"\n处理IMU数据出错: {str(e)}")

    def calculate_attitude(self):
        """计算小车姿态角度"""
        try:
            # 获取加速度计数据
            ax = self.imu_data['accel_x']
            ay = self.imu_data['accel_y']
            az = self.imu_data['accel_z']
            
            # 计算横滚角 (Roll) - 绕X轴旋转
            # roll = atan2(ay, az)
            if az != 0:
                roll_rad = math.atan2(ay, az)
                self.attitude_data['roll'] = math.degrees(roll_rad)
            
            # 计算俯仰角 (Pitch) - 绕Y轴旋转
            # pitch = atan2(-ax, sqrt(ay^2 + az^2))
            denominator = math.sqrt(ay*ay + az*az)
            if denominator != 0:
                pitch_rad = math.atan2(-ax, denominator)
                self.attitude_data['pitch'] = math.degrees(pitch_rad)
            
            # 偏航角 (Yaw) 需要通过陀螺仪积分或磁力计计算
            # 这里简化处理，使用陀螺仪Z轴数据作为偏航角速度的指示
            # 实际应用中需要更复杂的融合算法
            gyro_z = self.imu_data['gyro_z']
            self.attitude_data['yaw'] = math.degrees(gyro_z)  # 当前偏航角速度
            
        except Exception as e:
            print(f"姿态计算出错: {str(e)}")

    def print_imu_status(self):
        """打印IMU数据状态"""
        # 显示IMU数据
        if self.imu_enabled:
            current_time = time.time()
            data_age = current_time - self.imu_data['timestamp'] if self.imu_data['timestamp'] > 0 else 999
            status = "实时" if data_age < 1.0 else f"延迟{data_age:.1f}s"
            
            print(f"\nIMU数据 ({status}):")
            print(f"  加速度计: X={self.imu_data['accel_x']:6.3f} Y={self.imu_data['accel_y']:6.3f} Z={self.imu_data['accel_z']:6.3f} m/s²")
            print(f"  陀螺仪: X={self.imu_data['gyro_x']:6.3f} Y={self.imu_data['gyro_y']:6.3f} Z={self.imu_data['gyro_z']:6.3f} rad/s")
        else:
            print("\nIMU数据显示已关闭")
            
        # 显示姿态数据
        if self.attitude_enabled:
            print(f"\n小车姿态:")
            print(f"  横滚角(Roll): {self.attitude_data['roll']:6.2f}°")
            print(f"  俯仰角(Pitch): {self.attitude_data['pitch']:6.2f}°")
            print(f"  偏航角速度(Yaw Rate): {self.attitude_data['yaw']:6.2f}°/s")
        else:
            print("\n姿态数据显示已关闭")

    def signal_handler(self, signum, frame):
        """信号处理函数"""
        print("\n接收到中断信号，正在安全关闭...")
        self.shutdown()
        sys.exit(0)

    def shutdown(self):
        """安全关闭程序"""
        print("\n关闭IMU监听程序...")
        self.running = False
        
        # 关闭CAN总线
        if hasattr(self, 'bus'):
            try:
                self.bus.shutdown()
                print("CAN总线已关闭")
            except Exception as e:
                print(f"关闭CAN总线失败: {str(e)}")

    def run(self):
        """主运行循环"""
        # 打印控制说明
        print(__doc__)
        self.print_imu_status()
        
        try:
            while self.running:
                # 简单的键盘输入检测
                try:
                    key = input("按 'h' 切换IMU显示, 'a' 切换姿态显示, 'q' 退出: ").strip().lower()
                    
                    if key == 'q':
                        break
                    elif key == 'h':
                        self.imu_enabled = not self.imu_enabled
                        status = "开启" if self.imu_enabled else "关闭"
                        print(f"IMU数据显示已{status}")
                        self.print_imu_status()
                    elif key == 'a':
                        self.attitude_enabled = not self.attitude_enabled
                        status = "开启" if self.attitude_enabled else "关闭"
                        print(f"姿态数据显示已{status}")
                        self.print_imu_status()
                    else:
                        self.print_imu_status()
                        
                except KeyboardInterrupt:
                    break
                except EOFError:
                    break
        
        except Exception as e:
            print(f"\n程序异常: {str(e)}")
        
        finally:
            self.shutdown()

def main():
    try:
        monitor = ScoutMiniIMUMonitor()
        monitor.run()
    except KeyboardInterrupt:
        print("\n键盘中断，程序终止")
    except Exception as e:
        print(f"\n程序启动失败: {str(e)}")
        print("\n请检查:")
        print("1. CAN接口是否正确配置")
        print("2. 是否有足够的权限访问CAN设备")
        print("3. SCOUT MINI是否已连接并开机")

if __name__ == '__main__':
    main()
