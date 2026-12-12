#!/usr/bin/env python3
import time
import threading
from http.server import BaseHTTPRequestHandler, HTTPServer

import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from armor_detector.msg import Armors

LATEST = {"jpg": None}
PORT = 8080

class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path == "/":
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.end_headers()
            self.wfile.write(
                b"<html><head><title>armor live</title></head>"
                b"<body style='margin:0;background:#111'>"
                b"<img src='/stream' style='width:100%;max-width:1600px'>"
                b"</body></html>")
            return
        if self.path == "/stream":
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            while True:
                jpg = LATEST["jpg"]
                if jpg is None:
                    time.sleep(0.02)
                    continue
                try:
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n")
                    self.wfile.write(jpg)
                    self.wfile.write(b"\r\n")
                except Exception:
                    break
                time.sleep(1.0 / 30.0)
            return
        self.send_response(404)
        self.end_headers()

    def log_message(self, *args):
        pass

class LiveView(Node):
    def __init__(self):
        super().__init__("armor_live_view")
        self.br = CvBridge()
        self.count = 0
        self.colors = []
        self.create_subscription(Image, "/armor_detector/result_image", self.on_img, 1)
        self.create_subscription(Armors, "/armor_detector/armors", self.on_armors, 1)
        self.get_logger().info(f"浏览器打开 http://localhost:{PORT}")

    def on_img(self, msg):
        img = self.br.imgmsg_to_cv2(msg, "bgr8")
        text = f"armors: {self.count} {self.colors}"
        cv2.putText(img, text, (10, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 255, 0), 3)
        ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
        if ok:
            LATEST["jpg"] = buf.tobytes()

    def on_armors(self, msg):
        self.count = len(msg.armors)
        self.colors = ["RED" if a.color == 1 else "BLUE" for a in msg.armors]

def main():
    server = HTTPServer(("0.0.0.0", PORT), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()

    rclpy.init()
    node = LiveView()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
