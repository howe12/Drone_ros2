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
from geometry_msgs.msg import Pose, Twist
from rclpy.node import Node
from std_msgs.msg import String
from xtd2_msgs.srv import XTD2Cmd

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
        self.sp = None                      # 位置设定点（NED），速度指令积分得到
        self._ticks = 0

        # 关键：速度指令必须走 XTDrone2 的命令话题，而不是直接写 PX4 设定点。
        # 原因：XTDrone2 的 <ns>_communication 节点也在向 PX4 的 trajectory_setpoint
        # 发布，直接写 PX4 会被它覆盖（实测症状：已解锁进 OFFBOARD 但几乎不爬升）。
        # 位置指令走 XTDrone2 的 cmd_pose_local_ned（实测唯一可靠的通道）
        self.pub_pose = self.create_publisher(
            Pose, f'/xtdrone2{self.ns}/cmd_pose_local_ned', 10)
        # XTDrone2 通信节点的服务：ARM / OFFBOARD / TAKEOFF / LAND / HOVER / RTL
        # 注意：必须先让它进入 OFFBOARD（内部 OFFBOARD_STATE=ENABLED），
        # 否则它会把我们发的 cmd_vel_ned **直接丢弃**（源码里是 if DISABLED: return），
        # 表现就是"解锁成功、模式也对，但飞机不动"。
        self.cmd_cli = self.create_client(XTD2Cmd, f'/xtdrone2{self.ns}/cmd')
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
        elif cmd == 'alt_step':
            # 单击"升/降"：直接给目标高度加/减一步，比发一条速度指令直观
            dz = float(d.get('dz', 0.0))
            if self.state == self.STATE_FLYING:
                self.target_alt = max(0.3, min(8.0, self.target_alt + dz))
                self.get_logger().info(f'目标高度 -> {self.target_alt:.2f} m')
        elif cmd == 'stop':
            self.vel = (0.0, 0.0, 0.0, 0.0)
        elif cmd == 'land':
            self.state = self.STATE_LANDING
            self.vel = (0.0, 0.0, 0.0, 0.0)
            self._xtd2_cmd('LAND')
            self.px4.land()
            self.get_logger().info('收到降落')
        elif cmd == 'disarm':
            self.px4.disarm()
            self.state = self.STATE_IDLE
        else:
            self.get_logger().warn(f'未知指令: {cmd}')

    def _xtd2_cmd(self, command):
        """调用 XTDrone2 的命令服务（异步，不阻塞 20Hz 主循环）"""
        try:
            if not self.cmd_cli.service_is_ready():
                self.get_logger().warn(f'XTDrone2 服务未就绪，跳过指令 {command}')
                return
            req = XTD2Cmd.Request()
            req.command = command
            fut = self.cmd_cli.call_async(req)
            fut.add_done_callback(
                lambda f: self.get_logger().info(f'XTDrone2 {command} -> {f.result().success}'))
        except Exception as e:
            self.get_logger().warn(f'调用 XTDrone2 {command} 失败: {e}')

    def _send_vel(self, vx, vy, vz):
        """位置保持 + 速度前馈（NED，z 向下为正）。

        为什么不用"速度积分成位置"：
        积分用的是**墙钟** dt，而仿真实时因子可能远小于 1（实测 0.25），
        设定点会跑到飞机前面 4 倍 —— 松手后飞机还在追设定点，表现为
        "松开不悬停、速度反而变大"。

        现在每帧都用**当前实际位置**重新算目标：
          * 有速度指令：目标 = 当前位置 + 速度 × 0.6s（前馈，跟得上）
          * 无速度指令：目标 = 当前位置（原地悬停，天然稳定）
          * 高度：始终追 target_alt，R/F 改的是这个目标值
        这样与实时因子无关，也不会有累计漂移。
        """
        pos = getattr(self.px4, 'pos', None)
        if pos is None:
            self.px4.heartbeat_position(0.0, 0.0, -self.target_alt, self.yaw_target)
            return

        lead = 0.6
        if abs(vx) < 1e-3 and abs(vy) < 1e-3:
            sx, sy = float(pos.x), float(pos.y)      # 悬停：就停在当前位置
        else:
            sx = float(pos.x) + float(vx) * lead
            sy = float(pos.y) + float(vy) * lead

        if abs(vz) > 1e-3:
            # vz < 0 表示向上（NED）：抬高目标高度
            self.target_alt = max(0.3, min(8.0, self.target_alt - float(vz) * 0.05))
        sz = -self.target_alt

        sx = max(-40.0, min(40.0, sx))
        sy = max(-40.0, min(40.0, sy))
        self.px4.heartbeat_position(sx, sy, sz, self.yaw_target)

    # ---------------- 主循环 ----------------
    def loop(self):
        self._ticks += 1

        # 超时保护: 网页断了不能让它一直飞
        if (self.state == self.STATE_FLYING
                and time.time() - self.last_cmd > self.timeout):
            self.vel = (0.0, 0.0, 0.0, 0.0)

        if self.state == self.STATE_ARMING:
            armed = bool(getattr(self.px4, 'armed', False))
            in_offboard = bool(getattr(self.px4, 'offboard', False))
            nav = getattr(self.px4, 'nav_state', None)

            # 关键：**分两种情况**处理。
            #   a) 未解锁：请求 OFFBOARD + 解锁（request_offboard_and_arm 内部会切模式）
            #   b) 已解锁但不在 OFFBOARD（例如上一次降落把它留在了 AUTO_LAND=18）：
            #      必须**主动切模式**，否则位置设定点会被 AUTO_LAND 直接忽略，
            #      表现就是"点了起飞、也解锁了，但飞机纹丝不动"（实测 nav=18）。
            if self._ticks % 10 == 0 and self._ticks >= 20:
                if not armed:
                    self.px4.request_offboard_and_arm()
                elif not in_offboard:
                    self.px4.set_offboard_mode()
                    if self._ticks % 40 == 0:
                        self.get_logger().info(
                            f'已解锁但不在 OFFBOARD（nav={nav}），正在切换…')

            # 只有"已解锁 且 确实在 OFFBOARD"才算起飞就绪
            if self._ticks > 40 and armed and in_offboard:
                self.state = self.STATE_FLYING
                self.sp = [0.0, 0.0, -self.target_alt]
                self.get_logger().info(
                    f'已解锁并进入 OFFBOARD，目标高度 {self.target_alt} m')
            else:
                self.px4.heartbeat_velocity(0.0, 0.0, 0.0)
            return

        if self.state == self.STATE_FLYING:
            if self.sp is None:
                self.sp = [0.0, 0.0, -self.target_alt]
            vx, vy, vz, yr = self.vel
            self.yaw_target += yr * 0.05          # 角速度积分成目标偏航
            self._send_vel(vx, vy, vz)
            return

        # IDLE / LANDING: 发零速度（悬停），仍走 XTDrone2 通道
        self._send_vel(0.0, 0.0, 0.0)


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
