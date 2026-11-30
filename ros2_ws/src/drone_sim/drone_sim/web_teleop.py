#!/usr/bin/env python3
"""
网页遥控节点（web_teleop）
==========================
让**网页**成为遥控器：接收 JSON 指令，转成 PX4 Offboard 速度设定点。
配套 platform/app.py：网页按钮/键盘 -> /web_teleop/cmd -> 本节点 -> PX4。

订阅: <prefix>/web_teleop/cmd   (std_msgs/String, JSON)
    {"cmd":"takeoff","alt":2.5}
    {"cmd":"vel","vx":0.6,"vy":0.0,"vz":0.0,"yaw_rate":0.0}
    {"cmd":"land"}
    {"cmd":"stop"}          # 悬停
    {"cmd":"disarm"}

发布: PX4 /fmu/in/offboard_control_mode + /fmu/in/trajectory_setpoint（由 PX4Interface 统一封装）

安全设计（都比"能用"重要）:
  1. 只在收到 takeoff 且 EKF 稳定后才解锁并进 Offboard
  2. vel 指令有**超时保护**: 超过 1.5 s 没新指令就自动悬停（防止网页断开后一直飞）
  3. 速度限幅: 水平 ≤ max_speed（默认 1.0 m/s）、垂直 ≤ 0.6 m/s
  4. 降落走 PX4 的 LAND 模式，不自己写下降速度
"""
import json
import math
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from drone_sim.px4_interface import PX4Interface


class WebTeleop(Node):
    STATE_IDLE = 'IDLE'
    STATE_ARMING = 'ARMING'
    STATE_FLYING = 'FLYING'
    STATE_LANDING = 'LANDING'

    def __init__(self):
        super().__init__('web_teleop')
        self.declare_parameter('px4_ns', '/x500_0')
        self.declare_parameter('max_speed', 1.0)
        self.declare_parameter('max_vz', 0.6)
        self.declare_parameter('cmd_timeout', 1.5)
        self.declare_parameter('takeoff_alt', 2.0)

        self.ns = self.get_parameter('px4_ns').value
        self.max_v = float(self.get_parameter('max_speed').value)
        self.max_vz = float(self.get_parameter('max_vz').value)
        self.timeout = float(self.get_parameter('cmd_timeout').value)
        self.takeoff_alt = float(self.get_parameter('takeoff_alt').value)

        self.px4 = PX4Interface(self, ns=self.ns)
        self.state = self.STATE_IDLE
        self.vel = (0.0, 0.0, 0.0, 0.0)      # vx, vy, vz, yaw_rate
        self.yaw_target = 0.0                # 绝对偏航（PX4 设定点要的是角度不是角速度）
        self.last_cmd = 0.0
        self.target_alt = self.takeoff_alt
        self._ticks = 0

        self.create_subscription(String, f'{self.ns}/web_teleop/cmd', self.on_cmd, 10)
        self.create_timer(0.05, self.loop)      # 20 Hz 发设定点
        self.get_logger().info(
            f'web_teleop 就绪: ns={self.ns}, 限速 {self.max_v} m/s, '
            f'指令超时 {self.timeout}s 自动悬停')

    # ---------------- 指令 ----------------
    def on_cmd(self, msg):
        try:
            d = json.loads(msg.data)
        except Exception as e:
            self.get_logger().warn(f'指令不是合法 JSON: {e}')
            return
        cmd = str(d.get('cmd', '')).lower()
        self.last_cmd = time.time()

        if cmd == 'takeoff':
            self.target_alt = float(d.get('alt', self.takeoff_alt))
            self.state = self.STATE_ARMING
            self.get_logger().info(f'收到起飞: {self.target_alt} m')
        elif cmd == 'vel':
            vx = max(-self.max_v, min(self.max_v, float(d.get('vx', 0))))
            vy = max(-self.max_v, min(self.max_v, float(d.get('vy', 0))))
            vz = max(-self.max_vz, min(self.max_vz, float(d.get('vz', 0))))
            yr = max(-1.0, min(1.0, float(d.get('yaw_rate', 0))))
            self.vel = (vx, vy, vz, yr)
            self.yaw_target = self.px4.heading()
        elif cmd == 'stop':
            self.vel = (0.0, 0.0, 0.0, 0.0)
        elif cmd == 'land':
            self.state = self.STATE_LANDING
            self.vel = (0.0, 0.0, 0.0, 0.0)
            self.px4.land()
            self.get_logger().info('收到降落')
        elif cmd == 'disarm':
            self.px4.disarm()
            self.state = self.STATE_IDLE
        else:
            self.get_logger().warn(f'未知指令: {cmd}')

    # ---------------- 主循环 ----------------
    def loop(self):
        self._ticks += 1

        # 超时保护: 网页断了不能让它一直飞
        if (self.state == self.STATE_FLYING
                and time.time() - self.last_cmd > self.timeout):
            self.vel = (0.0, 0.0, 0.0, 0.0)

        if self.state == self.STATE_ARMING:
            if self._ticks > 20 and self.px4.request_offboard_and_arm():
                self.state = self.STATE_FLYING
                self.get_logger().info('已解锁并进入 Offboard')
                self.px4.heartbeat_position(0.0, 0.0, -self.target_alt)
            else:
                self.px4.heartbeat_velocity(0.0, 0.0, 0.0)
            return

        if self.state == self.STATE_FLYING:
            alt = self.px4.alt()
            # 还没到目标高度: 先垂直爬升
            if abs(alt - self.target_alt) > 0.25 and not any(self.vel[:3]):
                vz = max(-self.max_vz, min(self.max_vz,
                                           (self.target_alt - alt) * 0.8))
                self.vel = (0.0, 0.0, vz, 0.0)
                self.yaw_target = self.px4.heading()
            vx, vy, vz, yr = self.vel
            self.yaw_target += yr * 0.05          # 角速度积分成目标偏航
            self.px4.heartbeat_velocity(vx, vy, vz, self.yaw_target)
            return

        # IDLE / LANDING: 只发心跳
        self.px4.heartbeat_velocity(0.0, 0.0, 0.0)


def main():
    rclpy.init()
    node = WebTeleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
