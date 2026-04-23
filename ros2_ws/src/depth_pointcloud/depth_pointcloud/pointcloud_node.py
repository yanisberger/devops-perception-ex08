#!/usr/bin/env python3
"""
pointcloud_node.py
------------------
Subscribes to synchronized RGB + depth + CameraInfo from a simulated RGB-D
camera (e.g. PX4 gz_x500_depth), reprojects depth into a colored point cloud,
segments the dominant ground plane with RANSAC, and publishes:

    /perception/cloud_full       (sensor_msgs/PointCloud2)  colored full cloud
    /perception/cloud_ground     (sensor_msgs/PointCloud2)  RANSAC ground inliers
    /perception/cloud_obstacles  (sensor_msgs/PointCloud2)  everything else

Parameters:
    rgb_topic           (string, default: "/camera")
    depth_topic         (string, default: "/depth_camera")
    camera_info_topic   (string, default: "/camera_info")
    frame_id            (string, default: "camera_link")
    pixel_stride        (int,    default: 4)    # downsample for speed
    max_depth           (double, default: 20.0) # clip beyond this (meters)
    min_depth           (double, default: 0.2)
    ransac_threshold    (double, default: 0.05) # inlier distance (m)
    ransac_iterations   (int,    default: 150)
    sync_slop           (double, default: 0.05) # seconds
"""

from typing import Optional

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from std_msgs.msg import Header


def build_colored_cloud_msg(
    xyz: np.ndarray, rgb: np.ndarray, header: Header
) -> PointCloud2:
    """Create a PointCloud2 with fields x, y, z, rgb (RViz-friendly)."""
    assert xyz.shape[0] == rgb.shape[0]
    n = xyz.shape[0]

    # Structured array matching the field layout below
    dtype = np.dtype(
        [("x", np.float32), ("y", np.float32), ("z", np.float32), ("rgb", np.uint32)]
    )
    data = np.empty(n, dtype=dtype)
    data["x"] = xyz[:, 0].astype(np.float32)
    data["y"] = xyz[:, 1].astype(np.float32)
    data["z"] = xyz[:, 2].astype(np.float32)
    # Pack B,G,R -> 0x00RRGGBB (rgb is expected as a reinterpreted float in RViz
    # but the raw bytes are what matters; UINT32 with offset 12 works fine)
    r = rgb[:, 0].astype(np.uint32)
    g = rgb[:, 1].astype(np.uint32)
    b = rgb[:, 2].astype(np.uint32)
    data["rgb"] = (r << 16) | (g << 8) | b

    msg = PointCloud2()
    msg.header = header
    msg.height = 1
    msg.width = n
    msg.is_dense = True
    msg.is_bigendian = False
    msg.point_step = dtype.itemsize
    msg.row_step = msg.point_step * n
    msg.fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name="rgb", offset=12, datatype=PointField.UINT32, count=1),
    ]
    msg.data = data.tobytes()
    return msg


def ransac_plane(
    points: np.ndarray,
    threshold: float = 0.05,
    iterations: int = 150,
    rng: Optional[np.random.Generator] = None,
) -> np.ndarray:
    """
    RANSAC plane fit. Returns a boolean inlier mask of shape (N,).
    Plane is ax + by + cz + d = 0 with (a,b,c) unit normal.
    """
    if rng is None:
        rng = np.random.default_rng(0)

    n = points.shape[0]
    if n < 3:
        return np.zeros(n, dtype=bool)

    best_inliers = np.zeros(n, dtype=bool)
    best_count = 0

    for _ in range(iterations):
        idx = rng.choice(n, size=3, replace=False)
        p1, p2, p3 = points[idx]
        normal = np.cross(p2 - p1, p3 - p1)
        norm = np.linalg.norm(normal)
        if norm < 1e-8:
            continue
        normal = normal / norm
        d = -float(np.dot(normal, p1))

        # signed distance of every point to plane
        dist = np.abs(points @ normal + d)
        inliers = dist < threshold
        count = int(inliers.sum())
        if count > best_count:
            best_count = count
            best_inliers = inliers

    return best_inliers


class DepthPointCloudNode(Node):
    def __init__(self) -> None:
        super().__init__("depth_pointcloud")

        # --- parameters -----------------------------------------------------
        self.declare_parameter("rgb_topic", "/camera")
        self.declare_parameter("depth_topic", "/depth_camera")
        self.declare_parameter("camera_info_topic", "/camera_info")
        self.declare_parameter("frame_id", "camera_link")
        self.declare_parameter("pixel_stride", 4)
        self.declare_parameter("max_depth", 20.0)
        self.declare_parameter("min_depth", 0.2)
        self.declare_parameter("ransac_threshold", 0.05)
        self.declare_parameter("ransac_iterations", 150)
        self.declare_parameter("sync_slop", 0.05)

        rgb_topic = self.get_parameter("rgb_topic").value
        depth_topic = self.get_parameter("depth_topic").value
        cinfo_topic = self.get_parameter("camera_info_topic").value
        self.frame_id = self.get_parameter("frame_id").value
        self.pixel_stride = int(self.get_parameter("pixel_stride").value)
        self.max_depth = float(self.get_parameter("max_depth").value)
        self.min_depth = float(self.get_parameter("min_depth").value)
        self.ransac_thr = float(self.get_parameter("ransac_threshold").value)
        self.ransac_iter = int(self.get_parameter("ransac_iterations").value)
        slop = float(self.get_parameter("sync_slop").value)

        # --- camera intrinsics (populated on first CameraInfo msg) ---------
        self.K: Optional[np.ndarray] = None
        self._cinfo_sub = self.create_subscription(
            CameraInfo, cinfo_topic, self._on_cinfo, 10
        )

        # --- synced RGB + depth -------------------------------------------
        self.bridge = CvBridge()
        self.rgb_sub = Subscriber(self, Image, rgb_topic)
        self.depth_sub = Subscriber(self, Image, depth_topic)
        self.sync = ApproximateTimeSynchronizer(
            [self.rgb_sub, self.depth_sub], queue_size=10, slop=slop
        )
        self.sync.registerCallback(self._on_pair)

        # --- publishers ----------------------------------------------------
        self.pub_full = self.create_publisher(PointCloud2, "/perception/cloud_full", 5)
        self.pub_ground = self.create_publisher(
            PointCloud2, "/perception/cloud_ground", 5
        )
        self.pub_obstacles = self.create_publisher(
            PointCloud2, "/perception/cloud_obstacles", 5
        )

        self._frame_count = 0
        self.get_logger().info(
            f"Subscribed to RGB='{rgb_topic}', depth='{depth_topic}', "
            f"info='{cinfo_topic}'. Waiting for CameraInfo ..."
        )

    # -----------------------------------------------------------------------
    def _on_cinfo(self, msg: CameraInfo) -> None:
        if self.K is None:
            self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
            self.get_logger().info(
                f"Got CameraInfo. fx={self.K[0,0]:.1f} fy={self.K[1,1]:.1f} "
                f"cx={self.K[0,2]:.1f} cy={self.K[1,2]:.1f}"
            )

    def _on_pair(self, rgb_msg: Image, depth_msg: Image) -> None:
        if self.K is None:
            return

        try:
            # Gazebo often publishes Image with empty encoding
            if rgb_msg.encoding in ("", "rgb8"):
                rgb = self.bridge.imgmsg_to_cv2(rgb_msg, desired_encoding="passthrough")
                rgb = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
            else:
                rgb = self.bridge.imgmsg_to_cv2(rgb_msg, desired_encoding="bgr8")
            depth_raw = self.bridge.imgmsg_to_cv2(depth_msg)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f"cv_bridge failed: {exc}")
            return

        depth_m = self._to_meters(depth_raw)
        if depth_m is None:
            return

        # Resize RGB to depth shape if they differ
        if rgb.shape[:2] != depth_m.shape[:2]:
            rgb = cv2.resize(
                rgb, (depth_m.shape[1], depth_m.shape[0]), interpolation=cv2.INTER_AREA
            )

        xyz, colors = self._deproject(depth_m, rgb)
        if xyz.shape[0] == 0:
            return

        # --- RANSAC ground plane -------------------------------------------
        inliers = ransac_plane(
            xyz, threshold=self.ransac_thr, iterations=self.ransac_iter
        )

        header = Header()
        header.stamp = rgb_msg.header.stamp
        header.frame_id = self.frame_id

        self.pub_full.publish(build_colored_cloud_msg(xyz, colors, header))
        self.pub_ground.publish(
            build_colored_cloud_msg(xyz[inliers], colors[inliers], header)
        )
        self.pub_obstacles.publish(
            build_colored_cloud_msg(xyz[~inliers], colors[~inliers], header)
        )

        self._frame_count += 1
        if self._frame_count % 15 == 0:
            self.get_logger().info(
                f"[cloud] frame={self._frame_count} points={xyz.shape[0]} "
                f"ground={int(inliers.sum())} obstacles={int((~inliers).sum())}"
            )

    # -----------------------------------------------------------------------
    def _to_meters(self, depth: np.ndarray) -> Optional[np.ndarray]:
        """Normalize depth to float32 meters."""
        if depth.dtype == np.float32:
            return depth
        if depth.dtype == np.uint16:
            return depth.astype(np.float32) / 1000.0  # mm -> m
        if depth.dtype == np.float64:
            return depth.astype(np.float32)
        self.get_logger().warn(f"Unsupported depth dtype: {depth.dtype}")
        return None

    def _deproject(
        self, depth_m: np.ndarray, rgb_bgr: np.ndarray
    ) -> tuple[np.ndarray, np.ndarray]:
        """Back-project valid pixels to 3D camera-frame points + colors."""
        fx, fy = self.K[0, 0], self.K[1, 1]
        cx, cy = self.K[0, 2], self.K[1, 2]

        h, w = depth_m.shape
        s = self.pixel_stride
        us, vs = np.meshgrid(np.arange(0, w, s), np.arange(0, h, s))
        zs = depth_m[vs, us]

        valid = np.isfinite(zs) & (zs > self.min_depth) & (zs < self.max_depth)
        us = us[valid]
        vs = vs[valid]
        zs = zs[valid]

        xs = (us - cx) * zs / fx
        ys = (vs - cy) * zs / fy
        xyz = np.stack([xs, ys, zs], axis=1).astype(np.float32)

        # BGR -> RGB for the packed color
        bgr = rgb_bgr[vs, us]
        colors = bgr[:, ::-1].astype(np.uint8)
        return xyz, colors


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DepthPointCloudNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
