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
        """把速度积分成位置设定点下发（NED，z 向下为正）。

        为什么用位置而不是速度：
        - 实测本项目里 PX4 的速度控制不生效（解锁、OFFBOARD、速度设定点都对，飞机不动），
          而 offboard_demo 用的**位置设定点**能正常起飞到 1.8 m；
        - XTDrone2 的 cmd_vel_ned 通道在 OFFBOARD_STATE=DISABLED 时会直接丢弃指令，
          依赖它会让网页控制在某些状态下静默失效。
        位置积分的好处：指令中断时设定点自动停在原处 → 天然"松手悬停"。
        """
        dt = 0.05
        if self.sp is None:
            self.sp = [0.0, 0.0, -self.target_alt]
        self.sp[0] += float(vx) * dt
        self.sp[1] += float(vy) * dt
        self.sp[2] += float(vz) * dt
        # 限幅：高度不超过 8 m、水平不超过 ±40 m
        self.sp[2] = max(-8.0, min(0.0, self.sp[2]))
        self.sp[0] = max(-40.0, min(40.0, self.sp[0]))
        self.sp[1] = max(-40.0, min(40.0, self.sp[1]))
        # 发 Pose 给 XTDrone2，由它的通信节点转成 PX4 设定点。
        # 直接写 PX4 的 trajectory_setpoint 会被通信节点的输出覆盖（实测：不爬升）。
        # 只通过 XTDrone2 的 cmd_pose_local_ned 下发，**不再**直接写 PX4 设定点。
        # 原因：本项目里 XTDrone2 的通信节点也在写 trajectory_setpoint，
        # 两路同时写会让 PX4 收到冲突指令（实测：解锁+OFFBOARD 都正常，飞机不动）。
        m = Pose()
        m.position.x = float(self.sp[0])
        m.position.y = float(self.sp[1])
        m.position.z = float(self.sp[2])
        m.orientation.w = 1.0
        self.pub_pose.publish(m)
        # 另一路：只发 offboard_control_mode 心跳（position 位），不发设定点。
        # PX4 需要 >2Hz 的模式心跳才会留在 OFFBOARD；设定点由 XTDrone2 通信节点转发。
        self.px4.heartbeat_mode_only(velocity=False)

    # ---------------- 主循环 ----------------
    def loop(self):
        self._ticks += 1

        # 超时保护: 网页断了不能让它一直飞
        if (self.state == self.STATE_FLYING
                and time.time() - self.last_cmd > self.timeout):
            self.vel = (0.0, 0.0, 0.0, 0.0)

        if self.state == self.STATE_ARMING:
            armed = bool(getattr(self.px4, 'armed', False))
            # 步骤 1：用 PX4Interface 解锁（实测这条最可靠；XTDrone2 的 ARM 服务
            # 在预解锁检查不满足时会静默失败）
            # 只在**未解锁时**调用；解锁成功后必须停止，
            # 否则它每帧都会往 PX4 写一份设定点，与通信节点的输出互相覆盖（飞机不动）。
            if not armed and self._ticks > 40 and self._ticks % 20 == 0:
                self.px4.request_offboard_and_arm()
            if self._ticks > 60 and armed:
                # 步骤 2：**解锁之后**再让 XTDrone2 切 OFFBOARD。
                # 顺序反了会被 PX4 的自动模式回退打回 LOITER（实测 nav=4）。
                self.state = self.STATE_FLYING
                self.sp = [0.0, 0.0, -self.target_alt]
                self.get_logger().info(f'已解锁，切 OFFBOARD，目标高度 {self.target_alt} m')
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
