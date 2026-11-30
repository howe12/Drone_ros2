#!/usr/bin/env python3
"""
ROS 图像话题 -> JPEG 帧流（给 platform/app.py 的 /stream/cam 用）
================================================================
单独一个进程的意义: rclpy 的 spin 与 aiohttp 的事件循环混在一起容易互相拖死,
把订阅端放进独立进程, 用 stdout 传 JPEG 字节, 服务端只管转发。

用法: python3 cam_worker.py /x500_mono_cam_0/camera/image_raw
输出: stdout 连续的 JPEG 帧（SOI..EOI）
"""
import sys
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class CamWorker(Node):
    def __init__(self, topic):
        super().__init__('platform_cam_worker')
        self.topic = topic
        self.n = 0
        self.create_subscription(Image, topic, self.cb, qos_profile_sensor_data)

    def cb(self, msg):
        try:
            img = np.frombuffer(msg.data, dtype=np.uint8).reshape(
                msg.height, msg.width, -1)
            if msg.encoding == 'rgb8':
                img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
            # 降分辨率减少带宽（前端显示区不大）
            h, w = img.shape[:2]
            if w > 960:
                img = cv2.resize(img, (960, int(h * 960 / w)))
            ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 70])
            if ok:
                sys.stdout.buffer.write(buf.tobytes())
                sys.stdout.buffer.flush()
                self.n += 1
        except Exception as e:
            print(f'[cam] 编码失败: {e}', file=sys.stderr)


def main():
    topic = sys.argv[1] if len(sys.argv) > 1 else '/x500_mono_cam_0/camera/image_raw'
    rclpy.init()
    node = CamWorker(topic)
    print(f'[cam] 订阅 {topic}', file=sys.stderr)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
