#!/usr/bin/env python3
"""
测试图发布节点：循环读取本地图片，发布到 /image_raw，模拟真实相机
用途：没有物理相机时，让 armor_detector 能正常订阅处理

运行：
    ros2 run armor_detector image_publisher_test.py --ros-args -p image_path:=/绝对路径/test.jpg -p fps:=5
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2


class ImagePublisherTest(Node):
    def __init__(self):
        super().__init__("image_publisher_test")

        self.declare_parameter("image_path", "test.jpg")
        self.declare_parameter("topic", "/image_raw")
        self.declare_parameter("fps", 5.0)

        image_path = self.get_parameter("image_path").value
        topic = self.get_parameter("topic").value
        fps = float(self.get_parameter("fps").value)

        self.frame = cv2.imread(image_path)
        if self.frame is None:
            raise RuntimeError(f"读不到图: {image_path}")

        self.get_logger().info(f"加载测试图: {image_path}  shape={self.frame.shape}")

        qos = QoSProfile(
            depth=10,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.pub = self.create_publisher(Image, topic, qos)
        self.bridge = CvBridge()

        self.timer = self.create_timer(1.0 / fps, self.timer_cb)
        self.get_logger().info(f"开始发布到 {topic}, fps={fps}, QoS=RELIABLE/10")

    def timer_cb(self):
        msg = self.bridge.cv2_to_imgmsg(self.frame, "bgr8")
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "camera_link"
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = None
    try:
        node = ImagePublisherTest()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except RuntimeError as e:
        print(f"[image_publisher_test] {e}")
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
