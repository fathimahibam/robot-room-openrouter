import json
import math
import os
import time
from pathlib import Path

import cv2
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from cv_bridge import CvBridge
import torch
from ultralytics import YOLO, YOLOWorld

torch.set_num_threads(max(1, int(os.environ.get("OMP_NUM_THREADS", "2"))))
try:
    torch.set_num_interop_threads(1)
except RuntimeError:
    pass

from scene import CAM_HFOV, CAM_PITCH, CAM_X, CAM_Z, TARGETS, HEIGHTS, SIZES, clear_line

VOCABULARY = ["bottle", "book", "cup", "chair", "sports ball", "potted plant",
              "desk", "sofa", "umbrella", "laptop", "lamp",
              "backpack", "keyboard", "monitor"]


def map_overlay(image, pose):
    """Approximate map projections, explicitly marked as ground truth."""
    result = image.copy()
    if pose is None:
        return result
    x, y, yaw = pose
    h, w = result.shape[:2]
    f = w / (2 * math.tan(CAM_HFOV / 2))
    c, s = math.cos(yaw), math.sin(yaw)
    cp, sp = math.cos(-CAM_PITCH), math.sin(-CAM_PITCH)
    camx, camy = x + CAM_X * c, y + CAM_X * s
    for name, (tx, ty, z, _, support) in TARGETS.items():
        excluded = (name, support) if support else (name,)
        if math.hypot(tx-x, ty-y) > 8 or not clear_line(
                (x, y), (tx, ty), 0.02, excluded):
            continue
        sx, sy = SIZES[name]
        pixels = []
        for px in (tx-sx/2, tx+sx/2):
            for py in (ty-sy/2, ty+sy/2):
                dx, dy = px-camx, py-camy
                fwd, left = c*dx+s*dy, -s*dx+c*dy
                for pz in (z, z+HEIGHTS[name]):
                    up = pz - CAM_Z
                    # Account for gentle upward camera tilt (-CAM_PITCH > 0)
                    depth = fwd * cp + up * sp
                    if depth <= 0.05:
                        continue
                    up_cam = -fwd * sp + up * cp
                    pixels.append((w/2 - f*left/depth, h/2 - f*up_cam/depth))
        if not pixels:
            continue
        x1 = max(0, int(min(p[0] for p in pixels)))
        x2 = min(w-1, int(max(p[0] for p in pixels)))
        y1 = max(0, int(min(p[1] for p in pixels)))
        y2 = min(h-1, int(max(p[1] for p in pixels)))
        if x2 <= x1 or y2 <= y1:
            continue
        cv2.rectangle(result, (x1, y1), (x2, y2), (255, 220, 0), 2)
        cv2.putText(result, "MAP " + name, (x1, max(15, y1-5)),
                    cv2.FONT_HERSHEY_SIMPLEX, .48, (255, 220, 0), 1, cv2.LINE_AA)
    return result


class Vision(Node):
    def __init__(self):
        super().__init__("vision_detector")
        self.bridge = CvBridge()
        self.pose = None
        self.last_report = 0.0
        self.last_error = 0.0
        self.last_inference = 0.0
        try:
            self.inference_interval = 1.0 / max(0.2, min(10.0, float(
                os.environ.get("ROBOT_DETECTION_HZ", "0.5"))))
        except ValueError:
            self.inference_interval = 2.0
        # Default 0.05 preserves the change from vision.py.bak (0.25) so low-
        # confidence detections on flat-shaded Gazebo models remain visible.
        try:
            self.conf = max(0.01, min(0.95, float(
                os.environ.get("ROBOT_VISION_CONF", "0.05"))))
        except ValueError:
            self.conf = 0.05
        self.output = self.create_publisher(Image, "/camera/detections", 10)
        self.map_output = self.create_publisher(Image, "/camera/scene_labels", 10)
        self.objects = self.create_publisher(String, "/camera/objects", 10)
        self.create_subscription(Odometry, "/sim/pose", self.pose_cb, 10)
        self.create_subscription(Image, "/camera/image_raw", self.frame,
                                 qos_profile_sensor_data)
        if os.environ.get("ROBOT_VISION_MODEL") == "coco":
            self.model = self.coco_model()
        else:
            try:
                self.get_logger().info("Loading YOLO-World and its text encoder")
                self.model = YOLOWorld("yolov8s-worldv2.pt")
                self.model.set_classes(VOCABULARY)
                self.get_logger().info("YOLO-World vocabulary loaded")
            except Exception as exc:
                self.get_logger().warning(f"YOLO-World unavailable: {exc}. Using COCO.")
                self.model = self.coco_model()
        self.get_logger().info("Vision ready")

    def coco_model(self):
        cached = Path.home() / "robot_ws/simulation/yolo11n.pt"
        return YOLO(str(cached) if cached.exists() else "yolo11n.pt")

    def pose_cb(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        self.pose = (p.x, p.y, yaw)

    def publish_image(self, publisher, image, header):
        msg = self.bridge.cv2_to_imgmsg(image, "bgr8")
        msg.header = header
        publisher.publish(msg)

    def frame(self, msg):
        try:
            image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            self.publish_image(self.map_output, map_overlay(image, self.pose), msg.header)
            now = time.monotonic()
            if now - self.last_inference < self.inference_interval:
                return
            self.last_inference = now
            result = self.model.predict(image, device="cpu", conf=self.conf, verbose=False)[0]
            self.publish_image(self.output, result.plot(), msg.header)
            if result.boxes is not None and len(result.boxes):
                labels = [result.names[int(c)] for c in result.boxes.cls.tolist()]
                confs = result.boxes.conf.tolist()
                summary = [f"{name}:{conf:.2f}" for name, conf in sorted(
                    zip(labels, confs), key=lambda x: x[1], reverse=True)[:5]]
            else:
                labels = []
                summary = []
            self.objects.publish(String(data=json.dumps(labels)))
            if time.monotonic() - self.last_report > 10:
                self.get_logger().info(
                    f"Detector labels (conf>={self.conf:.2f}): {summary}")
                self.last_report = time.monotonic()
        except Exception as exc:
            if time.monotonic() - self.last_error > 5:
                self.get_logger().error(str(exc))
                self.last_error = time.monotonic()


def main():
    rclpy.init()
    node = Vision()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
