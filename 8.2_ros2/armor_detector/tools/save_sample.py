#!/usr/bin/env python3
import os
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
from armor_detector.msg import Armors

class SampleSaver(Node):
    def __init__(self):
        super().__init__("sample_saver")
        self.bridge = CvBridge()
        self.raw = None
        self.result = None
        self.armors = None
        self.done = False
        self.create_subscription(Image, "/image_raw", self.on_raw, 10)
        self.create_subscription(Image, "/armor_detector/result_image", self.on_result, 10)
        self.create_subscription(Armors, "/armor_detector/armors", self.on_armors, 10)
        os.makedirs("sample_out", exist_ok=True)
        self.get_logger().info("等待同帧数据...")

    def on_raw(self, msg):
        self.raw = msg

    def on_result(self, msg):
        self.result = msg
        self.try_save()

    def on_armors(self, msg):
        self.armors = msg

    def try_save(self):
        if self.done or self.raw is None or self.result is None or self.armors is None:
            return
        raw_img = self.bridge.imgmsg_to_cv2(self.raw, "bgr8")
        res_img = self.bridge.imgmsg_to_cv2(self.result, "bgr8")
        cv2.imwrite("sample_out/raw.png", raw_img)
        cv2.imwrite("sample_out/result.png", res_img)
        with open("sample_out/armors.txt", "w") as f:
            f.write("stamp: %d.%09d\n" % (self.armors.header.stamp.sec, self.armors.header.stamp.nanosec))
            f.write("frame_id: %s\n" % self.armors.header.frame_id)
            f.write("count: %d\n\n" % len(self.armors.armors))
            for i, a in enumerate(self.armors.armors):
                f.write("[%d] color=%s\n" % (i, "RED" if a.color == 1 else "BLUE"))
                for k in range(4):
                    f.write("  kpt%d=(%.2f, %.2f)\n" % (k, a.kpts[2*k], a.kpts[2*k+1]))
        self.get_logger().info("已保存 sample_out/raw.png result.png armors.txt")
        self.done = True

def main():
    rclpy.init()
    node = SampleSaver()
    while rclpy.ok() and not node.done:
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
