#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
SCOUT MINI 键盘直接控制程序

控制说明:
   u    i    o
   j    k    l  
   m    ,    .

q/z : 增加/减少最大速度 5%
w/x : 仅增加/减少线速度 5%
e/c : 仅增加/减少角速度 5%
space/k : 强制停止
b : 切换全向/普通模式
CTRL-C : 退出程序

速度调节模式:
v : 进入速度调节模式（小车停止，可安全调节速度）
n : 确认并应用调节的速度
"""

import can
import struct
import time
import threading
import sys
import select
import termios
import tty
import signal

class ScoutMiniKeyboardControl:
    def __init__(self):
        print("===== SCOUT MINI 键盘直接控制程序 =====")
        
        # 初始化变量
        self.current_linear = 0.0
        self.current_angular = 0.0
        self.last_cmd_time = time.time()
        self.control_enabled = False
        self.speed_adjustment_mode = False
        self.target_linear = 0.0
        self.target_angular = 0.0
        self.running = True
        
        # 在没有新的按键事件时，短时间保持上一次方向/速度，减少“按住仍间歇性停顿”
        self.hold_timeout = 0.3  # s，按键保持时间窗
        self.last_key_time = time.time()

        # 速度设置（基于实验确定的最小速度进行设置）
        self.max_linear_speed = 0.001  # m/s (实验确认的最小速度)
        self.max_angular_speed = 0.001  # rad/s (对应的最小角速度)
        
        # 全向模式标志
        self.omni_mode = False
        
        # 键值映射
        self.move_bindings = {
            'i': (1, 0),   # 前进
            'o': (1, -1),  # 前进+右转
            'j': (0, 1),   # 左转
            'l': (0, -1),  # 右转
            'u': (1, 1),   # 前进+左转
            ',': (-1, 0),  # 后退
            '.': (-1, 1),  # 后退+左转
            'm': (-1, -1), # 后退+右转
        }
        
        self.speed_bindings = {
            'q': (1.05, 1.05),  # 增加所有速度 5%
            'z': (0.95, 0.95),  # 减少所有速度 5%
            'w': (1.05, 1.0),   # 仅增加线速度 5%
            'x': (0.95, 1.0),   # 仅减少线速度 5%
            'e': (1.0, 1.05),   # 仅增加角速度 5%
            'c': (1.0, 0.95),   # 仅减少角速度 5%
        }
        
        # 设置CAN总线
        self.setup_can_bus()
        
        # 启动控制循环线程
        self.control_thread = threading.Thread(target=self.control_loop)
        self.control_thread.daemon = True
        self.control_thread.start()
        
        # 启动反馈监听线程
        self.feedback_thread = threading.Thread(target=self.monitor_feedback)
        self.feedback_thread.daemon = True
        self.feedback_thread.start()
        
        # 设置信号处理
        signal.signal(signal.SIGINT, self.signal_handler)
        
        print("节点初始化完成，等待键盘指令...")
        print(f"当前速度设置: 线速度={self.max_linear_speed:.5f} m/s, 角速度={self.max_angular_speed:.5f} rad/s")

    def setup_can_bus(self):
        """配置CAN总线接口"""
        try:
            self.bus = can.interface.Bus(
                channel='can2',
                bustype='socketcan',
                bitrate=500000
            )
            print("CAN总线初始化成功: can2")
        except Exception as e:
            print(f"CAN初始化失败: {str(e)}")
            print("请尝试以下步骤:")
            print("1. 检查物理连接是否正确")
            print("2. 设置CAN接口: sudo ip link set can2 up type can bitrate 500000")
            print("3. 添加用户权限: sudo usermod -a -G dialout $USER && newgrp dialout")
            raise

    def enable_control_mode(self):
        """使能CAN控制模式"""
        try:
            enable_msg = can.Message(
                arbitration_id=0x421,
                data=bytes([0x01]),  # 0x01 = CAN指令模式
                is_extended_id=False
            )
            self.bus.send(enable_msg)
            self.control_enabled = True
            print("已发送模式使能帧 (0x421), 切换到CAN控制模式")
        except Exception as e:
            print(f"发送使能帧失败: {str(e)}")
            self.control_enabled = False

    def control_loop(self):
        """主控制循环 - 发送运动控制帧"""
        while self.running:
            try:
                # 看门狗：若超过0.1s未收到新指令，或处于速度调节模式，则发送停止
                # 看门狗：若超过阈值未收到新指令，或处于速度调节模式，则发送停止
                if time.time() - self.last_cmd_time > 0.3 or self.speed_adjustment_mode:
                    # 发送停止指令
                    linear_speed = 0.0
                    angular_speed = 0.0
                else:
                    # 使用最新指令
                    linear_speed = self.current_linear
                    angular_speed = self.current_angular
                
                # 单位转换
                # 线速度：m/s → mm/s (乘以1000)
                # 角速度：rad/s → 0.001 rad/s (乘以1000，因为协议单位是0.001 rad/s)
                linear_speed_mm = int(round(linear_speed * 1000))
                angular_speed_mrad = int(round(angular_speed * 1000))
                # 限制速度范围
                # 线速度限制：±3000 mm/s (即±3 m/s)
                # 角速度限制：±2523 mrad/s (即±2.523 rad/s)
                linear_speed_mm = max(min(linear_speed_mm, 3000), -3000)
                angular_speed_mrad = max(min(angular_speed_mrad, 2523), -2523)
                
                # 构建CAN数据帧（8字节）
                control_data = struct.pack('<hh4x', linear_speed_mm, angular_speed_mrad)
                
                # 发送控制帧
                msg = can.Message(
                    arbitration_id=0x111,
                    data=control_data,
                    is_extended_id=False
                )
                self.bus.send(msg)
                
                time.sleep(0.02)  # 50Hz
                
            except Exception as e:
                print(f"发送控制帧失败: {str(e)}")
                time.sleep(0.1)

    def monitor_feedback(self):
        """监听底盘反馈信息"""
        print("开始监听底盘反馈...")
        while self.running:
            try:
                # 接收CAN消息
                msg = self.bus.recv(timeout=0.1)
                
                if msg:
                    # 状态反馈帧 (ID 0x211)
                    if msg.arbitration_id == 0x211:
                        error_code = msg.data[0]
                        control_mode = msg.data[1]
                        battery_voltage = struct.unpack_from('>H', msg.data, 2)[0] / 10.0
                        
                        mode_str = "待机" if control_mode == 0x00 else "CAN控制" if control_mode == 0x01 else "遥控"
                        print(f"\r状态: 错误码=0x{error_code:02X} | 模式={mode_str} | 电池={battery_voltage}V", end="", flush=True)
                    
                    # 运动反馈帧 (ID 0x221)
                    elif msg.arbitration_id == 0x221:
                        linear, angular = struct.unpack_from('<hh', msg.data)
                        # print(f"\r实际速度: {linear/1000.0:.2f} m/s | 角速度: {angular/1000.0:.2f} rad/s", end="", flush=True)
            
            except can.CanError:
                pass
            except Exception as e:
                if self.running:
                    print(f"\n处理反馈帧出错: {str(e)}")

    def get_key(self):
        """获取键盘输入"""
        tty.setraw(sys.stdin.fileno())
        # 降低轮询间隔，减少按键自动重复之间的空窗
        rlist, _, _ = select.select([sys.stdin], [], [], 0.02)
        if rlist:
            key = sys.stdin.read(1)
        else:
            key = ''
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
        return key

    def print_status(self):
        """打印当前状态"""
        mode = "全向模式" if self.omni_mode else "普通模式"
        adj_mode = "[速度调节模式]" if self.speed_adjustment_mode else ""
        print(f"\n当前设置: 线速度={self.max_linear_speed:.5f} m/s | 角速度={self.max_angular_speed:.5f} rad/s | {mode} {adj_mode}")

    def signal_handler(self, signum, frame):
        """信号处理函数"""
        print("\n接收到中断信号，正在安全关闭...")
        self.shutdown()
        sys.exit(0)

    def shutdown(self):
        """安全关闭程序"""
        print("\n关闭程序，发送停止指令...")
        self.running = False
        
        # 发送停止指令
        try:
            stop_data = bytearray([0]*8)
            stop_msg = can.Message(
                arbitration_id=0x111,
                data=stop_data,
                is_extended_id=False
            )
            self.bus.send(stop_msg)
            print("停止指令已发送")
        except Exception as e:
            print(f"发送停止指令失败: {str(e)}")
        
        # 关闭CAN总线
        if hasattr(self, 'bus'):
            try:
                self.bus.shutdown()
                print("CAN总线已关闭")
            except Exception as e:
                print(f"关闭CAN总线失败: {str(e)}")

    def run(self):
        """主运行循环"""
        self.settings = termios.tcgetattr(sys.stdin)
        
        # 打印控制说明
        print(__doc__)
        self.print_status()
        
        # 确保已启用CAN控制模式
        if not self.control_enabled:
            self.enable_control_mode()
        
        x = 0
        th = 0
        count = 0
        
        try:
            while self.running:
                key = self.get_key()
                if key:
                    self.last_key_time = time.time()
                
                if key == '\x03':  # Ctrl+C
                    break
                
                # 速度调节模式控制
                elif key == 'v':
                    if not self.speed_adjustment_mode:
                        self.speed_adjustment_mode = True
                        print("\n进入速度调节模式 - 小车将停止移动")
                        self.print_status()
                    
                elif key == 'n':
                    if self.speed_adjustment_mode:
                        self.speed_adjustment_mode = False
                        self.current_linear = self.target_linear
                        self.current_angular = self.target_angular
                        self.last_cmd_time = time.time()
                        print(f"\n退出速度调节模式，应用新速度: 线速度={self.current_linear:.5f} m/s, 角速度={self.current_angular:.5f} rad/s")
                        self.print_status()
                
                # 切换全向模式
                elif key == 'b':
                    self.omni_mode = not self.omni_mode
                    if self.omni_mode:
                        print("\n切换到全向模式")
                        self.move_bindings['.'] = (-1, -1)
                        self.move_bindings['m'] = (-1, 1)
                    else:
                        print("\n切换到普通模式")
                        self.move_bindings['.'] = (-1, 1)
                        self.move_bindings['m'] = (-1, -1)
                    self.print_status()
                
                # 移动控制
                elif key in self.move_bindings.keys():
                    x = self.move_bindings[key][0]
                    th = self.move_bindings[key][1]
                    count = 0
                
                # 速度调节
                elif key in self.speed_bindings.keys():
                    self.max_linear_speed *= self.speed_bindings[key][0]
                    self.max_angular_speed *= self.speed_bindings[key][1]
                    
                    # 限制速度范围（移除最低速度限制，允许更精细调节）
                    self.max_linear_speed = max(min(self.max_linear_speed, 3.0), 0.001)
                    self.max_angular_speed = max(min(self.max_angular_speed, 2.523), 0.001)
                    
                    count = 0
                    self.print_status()
                
                # 停止
                elif key == ' ' or key == 'k':
                    x = 0
                    th = 0
                    self.current_linear = 0
                    self.current_angular = 0
                    self.target_linear = 0
                    self.target_angular = 0
                    count = 0
                    print("\n强制停止")
                
                # 未知按键
                else:
                    # 无按键：在保持时间窗内维持上一次方向，超过时间窗再停止
                    if key == '' and (time.time() - self.last_key_time) <= self.hold_timeout:
                        pass  # 保持 x/th 不变
                    else:
                        x = 0
                        th = 0
                    count = 0
                
                # 计算目标速度（添加方向补偿以平衡前后、左右速度差异）
                # 后退补偿：后退需要更大的速度才能达到与前进相同的效果
                linear_compensation = 2.0 if x < 0 else 1.0  # 后退时速度翻倍
                # 右转补偿：右转需要更大的速度才能达到与左转相同的效果  
                angular_compensation = 2.0 if th < 0 else 1.0  # 右转时速度翻倍
                
                target_linear = self.max_linear_speed * x * linear_compensation
                target_angular = self.max_angular_speed * th * angular_compensation
                
                # 根据模式更新速度
                if self.speed_adjustment_mode:
                    # 在调节模式下，更新目标速度但不应用到小车
                    self.target_linear = target_linear
                    self.target_angular = target_angular
                    if key in self.move_bindings.keys():
                        print(f"\r调节速度: 目标线速度={target_linear:.5f} m/s, 目标角速度={target_angular:.5f} rad/s", end="", flush=True)
                else:
                    # 直接应用目标速度（移除过度平滑控制）
                    self.current_linear = target_linear
                    self.current_angular = target_angular
                    self.last_cmd_time = time.time()
                
                time.sleep(0.05)  # 20Hz键盘检测
        
        except Exception as e:
            print(f"\n程序异常: {str(e)}")
        
        finally:
            self.shutdown()
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)

def main():
    try:
        controller = ScoutMiniKeyboardControl()
        controller.run()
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


