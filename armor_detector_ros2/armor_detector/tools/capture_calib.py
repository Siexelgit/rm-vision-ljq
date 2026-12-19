#!/usr/bin/env python3
import os
import threading

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image

class Capture(Node):
    def __init__(self):
        super().__init__("capture_calib")
        self.declare_parameter("out_dir", os.path.expanduser("~/calib"))
        self.out = self.get_parameter("out_dir").value
        os.makedirs(self.out, exist_ok=True)
        self.bridge = CvBridge()
        self.latest = None
        self.create_subscription(Image, "/image_raw", self.cb, 1)
        self.idx = len([f for f in os.listdir(self.out) if f.endswith(".png")])
        print(f"输出目录: {self.out}")

    def cb(self, msg):
        self.latest = self.bridge.imgmsg_to_cv2(msg, "bgr8")

    def save(self):
        if self.latest is None:
            print("还没收到图像")
            return
        path = os.path.join(self.out, f"calib_{self.idx:03d}.png")
        cv2.imwrite(path, self.latest)
        print(f"已保存 {path}  shape={self.latest.shape}")
        self.idx += 1

rclpy.init()
node = Capture()
threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
while True:
    line = input("回车保存 / q 退出: ").strip()
    if line.lower() == "q":
        break
    node.save()
rclpy.shutdown()
