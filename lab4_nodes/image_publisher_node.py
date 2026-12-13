"""Publishes frames from a webcam on /image_raw.

Mirrors a plain OpenCV loop (V4L2 + MJPG, read as fast as the camera delivers)
on a background thread, so the frame rate is limited only by the camera.
"""
import threading
import time

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image


class ImagePublisher(Node):
    def __init__(self):
        super().__init__('image_publisher')
        self.declare_parameter('source', 0)          
        self.declare_parameter('frame_id', 'camera_optical_frame')
        self.declare_parameter('width', 640)         
        self.declare_parameter('height', 480)

        idx = int(self.get_parameter('source').value)
        self.frame_id = self.get_parameter('frame_id').value
        self.running = True

        self.cap = cv2.VideoCapture(idx, cv2.CAP_V4L2)   # V4L2 = Linux camera backend
        if not self.cap.isOpened():
            self.cap = cv2.VideoCapture(idx)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(self.get_parameter('width').value))
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(self.get_parameter('height').value))
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)        

        if not self.cap.isOpened():
            self.get_logger().error(
                f'Cannot open camera {idx}. Try source:=1 or 2 (check `ls /dev/video*`).')
            raise RuntimeError('camera not available')

        
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
        self.pub = self.create_publisher(Image, '/image_raw', qos)

        w = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        h = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        fps = self.cap.get(cv2.CAP_PROP_FPS)
        self.get_logger().info(f'Publishing camera {idx} on /image_raw at {w}x{h}, camera fps={fps}')

        self.thread = threading.Thread(target=self.camera_loop, daemon=True)
        self.thread.start()

    def camera_loop(self):
        failures = 0
        while self.running and rclpy.ok():
            ok, frame = self.cap.read()
            if not ok:
                failures += 1
                if failures > 100:
                    self.get_logger().error('Camera stopped delivering frames.')
                    return
                time.sleep(0.01)
                continue
            failures = 0

            msg = Image()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.frame_id
            msg.height, msg.width = frame.shape[:2]
            msg.encoding = 'bgr8'
            msg.is_bigendian = 0
            msg.step = msg.width * 3
            msg.data = frame.tobytes()
            self.pub.publish(msg)

    def destroy_node(self):
        self.running = False
        self.thread.join(timeout=1.0)
        self.cap.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ImagePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()