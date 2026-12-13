"""Subscribes to /image_raw, detects faces (Haar cascade),
publishes /image_with_detection and /raw_detection (BBoxArray)."""
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image
from lab4_detection.msg import BBox, BBoxArray

CASCADE_PATH = '/usr/share/opencv4/haarcascades/haarcascade_frontalface_default.xml'


class Detector(Node):
    def __init__(self):
        super().__init__('detector')
        self.declare_parameter('focal_length_px', 600.0)  # camera focal length (pixels) for pose
        self.declare_parameter('object_width_m', 0.16)    # real face width: ~16 cm
        self.declare_parameter('detect_width', 320)       # run detection on a downscaled frame

        self.f = float(self.get_parameter('focal_length_px').value)
        self.real_w = float(self.get_parameter('object_width_m').value)
        self.detect_width = int(self.get_parameter('detect_width').value)

        self.cascade = cv2.CascadeClassifier(CASCADE_PATH)
        if self.cascade.empty():
            raise RuntimeError(f'Could not load cascade: {CASCADE_PATH}')

        # must match the publisher: best effort, newest frame only
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
        self.sub = self.create_subscription(Image, '/image_raw', self.cb, qos)
        self.pub_img = self.create_publisher(Image, '/image_with_detection', 1)
        self.pub_det = self.create_publisher(BBoxArray, '/raw_detection', 10)
        self.get_logger().info('Face detector running')

    # ---------- face detection ----------
    def detect_faces(self, frame):
        h, w = frame.shape[:2]
        scale = self.detect_width / w if w > self.detect_width else 1.0
        small = cv2.resize(frame, (int(w * scale), int(h * scale))) if scale < 1.0 else frame
        gray = cv2.equalizeHist(cv2.cvtColor(small, cv2.COLOR_BGR2GRAY))
        faces = self.cascade.detectMultiScale(gray, scaleFactor=1.2,
                                              minNeighbors=5, minSize=(30, 30))
        # scale boxes back up to the original frame size
        return [(x / scale, y / scale, fw / scale, fh / scale) for (x, y, fw, fh) in faces]

    # ---------- bonus: pinhole pose estimate ----------
    def make_bbox(self, x, y, w, h, img_w, img_h):
        b = BBox()
        b.x, b.y, b.w, b.h = float(x), float(y), float(w), float(h)
        z = self.f * self.real_w / max(w, 1.0)
        cx, cy = x + w / 2.0, y + h / 2.0
        b.pose.position.x = float((cx - img_w / 2.0) * z / self.f)
        b.pose.position.y = float((cy - img_h / 2.0) * z / self.f)
        b.pose.position.z = float(z)
        b.pose.orientation.w = 1.0
        return b

    # ---------- callback ----------
    def cb(self, msg: Image):
        if msg.encoding != 'bgr8':
            self.get_logger().warning('Expected bgr8 input', once=True)
            return
        frame = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3).copy()

        arr = BBoxArray()
        arr.header = msg.header
        for (x, y, w, h) in self.detect_faces(frame):
            b = self.make_bbox(x, y, w, h, msg.width, msg.height)
            arr.boxes.append(b)
            cv2.rectangle(frame, (int(x), int(y)), (int(x + w), int(y + h)), (0, 255, 0), 2)
            cv2.putText(frame, f'z={b.pose.position.z:.2f}m', (int(x), max(int(y) - 8, 12)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        self.pub_det.publish(arr)

        out = Image()
        out.header = msg.header
        out.height, out.width = frame.shape[:2]
        out.encoding = 'bgr8'
        out.step = out.width * 3
        out.data = frame.tobytes()
        self.pub_img.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = Detector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()