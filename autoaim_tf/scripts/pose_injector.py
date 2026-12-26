import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from geometry_msgs.msg import PoseStamped

class PoseInjector(Node):
    def __init__(self):
        super().__init__("pose_injector")
        self.pub = self.create_publisher(PoseStamped, "/target_pose", 10)
        self.create_timer(0.2, self.tick)

    def tick(self):
        m = PoseStamped()
        m.header.stamp = (self.get_clock().now() - Duration(seconds=0.05)).to_msg()
        m.header.frame_id = "camera_optical_frame"
        m.pose.position.x = 0.0
        m.pose.position.y = 0.0
        m.pose.position.z = 2.0
        m.pose.orientation.w = 1.0
        self.pub.publish(m)

def main():
    rclpy.init()
    rclpy.spin(PoseInjector())
    rclpy.shutdown()

main()
