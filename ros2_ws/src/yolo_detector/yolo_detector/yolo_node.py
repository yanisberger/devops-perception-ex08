#!/usr/bin/env python3
"""
yolo_node.py
------------
ROS2 node for real-time object detection using YOLOv8/YOLOv11 (Ultralytics).

Subscribes:
    <image_topic>  (sensor_msgs/Image)  - RGB camera stream

Publishes:
    /perception/detections        (perception_msgs/DetectionArray)
    /perception/image_annotated   (sensor_msgs/Image)  - input frame with bboxes drawn

Parameters:
    image_topic           (string, default: "/camera")
    model_name            (string, default: "yolov8n.pt")   # nano = fast on CPU
    confidence_threshold  (double, default: 0.35)
    device                (string, default: "cpu")
    fps_log_interval      (int,    default: 30)              # log every N frames
"""

import time
from collections import deque

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image

from perception_msgs.msg import Detection2D, DetectionArray


class YoloDetector(Node):
    def __init__(self) -> None:
        super().__init__("yolo_detector")

        # --- parameters -----------------------------------------------------
        self.declare_parameter("image_topic", "/camera")
        self.declare_parameter("model_name", "yolov8n.pt")
        self.declare_parameter("confidence_threshold", 0.35)
        self.declare_parameter("device", "cpu")
        self.declare_parameter("fps_log_interval", 30)

        image_topic = self.get_parameter("image_topic").value
        self.model_name = self.get_parameter("model_name").value
        self.conf_thr = float(self.get_parameter("confidence_threshold").value)
        self.device = self.get_parameter("device").value
        self.fps_log_interval = int(self.get_parameter("fps_log_interval").value)

        # --- model (lazy import so colcon build doesn't pull torch) --------
        self.get_logger().info(f"Loading YOLO model '{self.model_name}' on '{self.device}' ...")
        from ultralytics import YOLO  # noqa: WPS433 (local import intentional)

        self.model = YOLO(self.model_name)
        # Warm-up pass on a dummy frame so the first real frame isn't massively slow.
        dummy = np.zeros((320, 320, 3), dtype=np.uint8)
        self.model.predict(dummy, device=self.device, verbose=False)
        self.get_logger().info("Model loaded and warmed up.")

        # --- I/O -----------------------------------------------------------
        self.bridge = CvBridge()
        self.sub = self.create_subscription(Image, image_topic, self._on_image, 10)
        self.det_pub = self.create_publisher(DetectionArray, "/perception/detections", 10)
        self.viz_pub = self.create_publisher(Image, "/perception/image_annotated", 10)

        # --- perf bookkeeping ----------------------------------------------
        self._frame_count = 0
        self._inference_times_ms: deque[float] = deque(maxlen=60)
        self._wall_time_marks: deque[float] = deque(maxlen=60)

        self.get_logger().info(f"Subscribed to '{image_topic}'. Ready.")

    # -----------------------------------------------------------------------
    def _on_image(self, msg: Image) -> None:
        try:
            # Gazebo often publishes Image with empty encoding; handle manually
            if msg.encoding in ("", "rgb8"):
                frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
                frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
            else:
                frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f"cv_bridge conversion failed: {exc}")
            return

        t_start = time.perf_counter()
        results = self.model.predict(
            frame,
            conf=self.conf_thr,
            device=self.device,
            verbose=False,
        )
        inference_ms = (time.perf_counter() - t_start) * 1000.0
        self._inference_times_ms.append(inference_ms)
        self._wall_time_marks.append(time.perf_counter())

        # --- build DetectionArray ------------------------------------------
        det_array = DetectionArray()
        det_array.header = msg.header
        det_array.image_width = frame.shape[1]
        det_array.image_height = frame.shape[0]
        det_array.inference_time_ms = float(inference_ms)

        names = self.model.names  # {id: name}
        annotated = frame.copy()

        if results and results[0].boxes is not None:
            boxes = results[0].boxes
            xyxy = boxes.xyxy.cpu().numpy().astype(int)
            confs = boxes.conf.cpu().numpy()
            cls_ids = boxes.cls.cpu().numpy().astype(int)

            for (x1, y1, x2, y2), conf, cid in zip(xyxy, confs, cls_ids):
                det = Detection2D()
                det.header = msg.header
                det.x_min = int(x1)
                det.y_min = int(y1)
                det.x_max = int(x2)
                det.y_max = int(y2)
                det.class_id = int(cid)
                det.class_name = str(names.get(int(cid), "unknown"))
                det.confidence = float(conf)
                det_array.detections.append(det)

                # draw
                cv2.rectangle(annotated, (x1, y1), (x2, y2), (0, 255, 0), 2)
                label = f"{det.class_name} {conf:.2f}"
                cv2.putText(
                    annotated,
                    label,
                    (x1, max(20, y1 - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    (0, 255, 0),
                    2,
                )

        # HUD: FPS + inference time
        fps = self._current_fps()
        avg_inf = float(np.mean(self._inference_times_ms)) if self._inference_times_ms else 0.0
        cv2.putText(
            annotated,
            f"FPS: {fps:5.1f}   inf: {avg_inf:5.1f} ms   dets: {len(det_array.detections)}",
            (10, 25),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (0, 255, 255),
            2,
        )

        # --- publish --------------------------------------------------------
        self.det_pub.publish(det_array)
        viz_msg = self.bridge.cv2_to_imgmsg(annotated, encoding="bgr8")
        viz_msg.header = msg.header
        self.viz_pub.publish(viz_msg)

        # --- periodic log --------------------------------------------------
        self._frame_count += 1
        if self._frame_count % self.fps_log_interval == 0:
            self.get_logger().info(
                f"[perf] frames={self._frame_count}  FPS={fps:.1f}  "
                f"avg_inference={avg_inf:.1f} ms  detections/frame~{len(det_array.detections)}"
            )

    def _current_fps(self) -> float:
        if len(self._wall_time_marks) < 2:
            return 0.0
        span = self._wall_time_marks[-1] - self._wall_time_marks[0]
        if span <= 0:
            return 0.0
        return (len(self._wall_time_marks) - 1) / span


def main(args=None) -> None:
    rclpy.init(args=args)
    node = YoloDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
