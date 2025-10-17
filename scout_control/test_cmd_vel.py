#!/usr/bin/env python3
"""
测试脚本：发布/cmd_vel话题来测试Scout控制系统
使用方向键控制机器人移动
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import sys
import select
import termios
import tty

class CmdVelTester(Node):
    def __init__(self):
        super().__init__('cmd_vel_tester')
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.get_logger().info('CmdVel Tester started. Use WASD keys to control:')
        self.get_logger().info('W/S: Forward/Backward, A/D: Left/Right, Q: Quit')
        
        # 速度参数
        self.linear_speed = 0.5  # m/s
        self.angular_speed = 1.0  # rad/s
        
    def get_key(self):
        """获取键盘输入"""
        if sys.platform == 'win32':
            import msvcrt
            if msvcrt.kbhit():
                return msvcrt.getch().decode('utf-8').lower()
            return None
        else:
            # Linux/Mac
            if select.select([sys.stdin], [], [], 0) == ([sys.stdin], [], []):
                return sys.stdin.read(1).lower()
            return None
    
    def publish_twist(self, linear_x=0.0, angular_z=0.0):
        """发布Twist消息"""
        msg = Twist()
        msg.linear.x = linear_x
        msg.angular.z = angular_z
        self.publisher.publish(msg)
        
        if linear_x != 0 or angular_z != 0:
            self.get_logger().info(f'Published: linear_x={linear_x:.2f}, angular_z={angular_z:.2f}')
    
    def run(self):
        """主运行循环"""
        if sys.platform != 'win32':
            # 设置终端为非阻塞模式 (Linux/Mac)
            old_settings = termios.tcgetattr(sys.stdin)
            tty.setraw(sys.stdin.fileno())
        
        try:
            while rclpy.ok():
                key = self.get_key()
                
                if key == 'w':  # 前进
                    self.publish_twist(self.linear_speed, 0.0)
                elif key == 's':  # 后退
                    self.publish_twist(-self.linear_speed, 0.0)
                elif key == 'a':  # 左转
                    self.publish_twist(0.0, self.angular_speed)
                elif key == 'd':  # 右转
                    self.publish_twist(0.0, -self.angular_speed)
                elif key == 'q':  # 退出
                    self.get_logger().info('Quitting...')
                    break
                elif key is None:
                    # 没有按键，发送停止命令
                    self.publish_twist(0.0, 0.0)
                
                # 短暂休眠
                rclpy.spin_once(self, timeout_sec=0.1)
                
        except KeyboardInterrupt:
            self.get_logger().info('Interrupted by user')
        finally:
            # 发送停止命令
            self.publish_twist(0.0, 0.0)
            
            if sys.platform != 'win32':
                # 恢复终端设置 (Linux/Mac)
                termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)

def main(args=None):
    rclpy.init(args=args)
    
    tester = CmdVelTester()
    
    try:
        tester.run()
    finally:
        tester.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()