# Übungsblatt 08 — Perception

**DevOps for Cyber-Physical Systems 2026**

Yanis Berger

Repository: <https://github.com/yanisberger/devops-perception-ex08>



## Table of contents

1. [Project structure](#project-structure)
2. [Setup](#setup)
3. [Aufgabe 1 — Object Detection with YOLO](#aufgabe-1--object-detection-with-yolo)
4. [Aufgabe 2 — Depth Estimation & 3D Point Cloud](#aufgabe-2--depth-estimation--3d-point-cloud)
5. [Docker](#docker)
6. [Issues](#Issues)

## Project structure

```
.
├── Dockerfile                  # Extends erdemuysalx/px4-sitl with the pip deps
├── setup_deps.sh               # Same pip install steps as a standalone script
├── ros2_ws/
│   └── src/
│       ├── perception_msgs/    # Custom messages: Detection2D, DetectionArray
│       ├── yolo_detector/      # Aufgabe 1: YOLOv8 node + launch file
│       └── depth_pointcloud/   # Aufgabe 2: RGB-D -> PointCloud2 + RANSAC node
├── media/                      # Screenshots and demo recordings
└── README.md
```

Three ROS2 packages:

- **`perception_msgs`** (ament_cmake) defines `Detection2D.msg` (single bbox + class + confidence) and `DetectionArray.msg` (detections from one frame + inference time).
- **`yolo_detector`** (ament_python) the YOLO node. Subscribes to a camera topic, publishes `DetectionArray` and an annotated image with bounding boxes and a HUD (FPS / inference latency).
- **`depth_pointcloud`** (ament_python) subscribes to synchronized RGB + depth + `CameraInfo`, back-projects to 3D, publishes three `PointCloud2` topics (full colored cloud, RANSAC ground inliers, obstacles = non-ground).

## Setup

### Prerequisites

- Docker Desktop (tested on Intel Mac, macOS 26 Tahoe)
-  10 GB RAM allocated to Docker 
- The `px4-sim` base image built locally from <https://github.com/erdemuysalx/px4-sim>

Build the base image once (this takes almost an hour and gives you ROS2 Jazzy + Gazebo Harmonic + PX4 + MAVROS + NoVNC in one container):

```bash
git clone https://github.com/erdemuysalx/px4-sim
cd px4-sim
# The scripts ship with CRLF line endings on some fetches, I had to strip them on macOS:
for f in build.sh px4_entrypoint.sh ros_entrypoint.sh; do sed -i '' $'s/\r$//' "$f"; done
chmod +x build.sh
./build.sh --all
docker compose up -d
```

Open <http://localhost:6080/vnc.html> in browser (password `1234`) for the GUI.

### Get this workspace into the container

```bash
git clone https://github.com/yanisberger/devops-perception-ex08.git
docker cp devops-perception-ex08/ros2_ws px4_sitl:/root/
docker cp devops-perception-ex08/setup_deps.sh px4_sitl:/root/
```

### Install Python dependencies

Inside a container shell:

```bash
docker exec -it px4_sitl bash
bash /root/setup_deps.sh
```

This installs pinned versions of numpy, OpenCV, PyTorch 2.3.1 CPU, and Ultralytics 8.2.103. See [Known issues](#known-issues) for why the pins matter.

### Build the ROS2 workspace

```bash
source /opt/ros/jazzy/setup.bash
cd /root/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

The build should finish with `Summary: 3 packages finished`. Sanity-check with:

```bash
ros2 interface show perception_msgs/msg/DetectionArray
```

## Aufgabe 1 — Object Detection with YOLO

### What it does

A ROS2 node (`yolo_detector/yolo_node.py`) that:

- Subscribes to an RGB camera topic (remapped to `/camera`)
- Runs YOLOv8-nano inference on every frame (CPU)
- Publishes `perception_msgs/DetectionArray` with every detected bounding box, class name, confidence, and inference time in ms
- Publishes `/perception/image_annotated` — the input frame with bounding boxes, class labels, and a yellow HUD showing live FPS / avg inference / detection count
- Logs a `[perf]` summary every 30 frames

### How to run

Four terminal windows (four `docker exec -it px4_sitl bash` sessions).

**Shell 1 — PX4 + Gazebo with a monocular-camera drone:**

```bash
cd /root/PX4-Autopilot
make px4_sitl gz_x500_mono_cam
```

Wait for the drone to appear in the NoVNC Gazebo window.

**Shell 2 — bridge Gazebo camera topics into ROS2:**

```bash
source /opt/ros/jazzy/setup.bash
source /root/ros2_ws/install/setup.bash

ros2 run ros_gz_bridge parameter_bridge \
  /world/default/model/x500_mono_cam_0/link/camera_link/sensor/camera/image@sensor_msgs/msg/Image@gz.msgs.Image \
  /world/default/model/x500_mono_cam_0/link/camera_link/sensor/camera/camera_info@sensor_msgs/msg/CameraInfo@gz.msgs.CameraInfo \
  --ros-args \
    -r /world/default/model/x500_mono_cam_0/link/camera_link/sensor/camera/image:=/camera \
    -r /world/default/model/x500_mono_cam_0/link/camera_link/sensor/camera/camera_info:=/camera_info
```

**Shell 3 — YOLO node:**

```bash
source /opt/ros/jazzy/setup.bash
source /root/ros2_ws/install/setup.bash
ros2 launch yolo_detector yolo.launch.py image_topic:=/camera
```

First run downloads `yolov8n.pt` (~6 MB). The node will log `Model loaded and warmed up.` -> `Subscribed to '/camera'. Ready.` and then start printing `[perf]` lines.

**Shell 4 — spawn a person to detect:**

```bash
gz service -s /world/default/create \
  --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean \
  --timeout 5000 --req 'sdf: "<?xml version=\"1.0\" ?><sdf version=\"1.9\"><include><uri>https://fuel.gazebosim.org/1.0/OpenRobotics/models/Standing person</uri><name>person1</name><pose>4 0 0 0 0 0</pose></include></sdf>"'
```

**Visualize the annotated stream** (any shell):

```bash
ros2 run rqt_image_view rqt_image_view
```

In the topic dropdown, select /perception/image_annotated
### Results

YOLOv8-nano on CPU (no GPU passthrough on Intel Mac Docker) achieves roughly **2–3 FPS** with ~400 ms average inference latency per frame. When a person is spawned in front of the drone, YOLO detects them with ~0.8 confidence and publishes the bounding box.

![YOLO detection in rqt_image_view with Gazebo world](media/aufgabe1_detection_rqt.png)

*Left: Gazebo world with the x500 drone and a spawned person. Right: `/perception/image_annotated` showing the drone's camera view with a green bounding box around the person, label `person 0.81`, and HUD text `FPS: 2.1  inf: 458.8 ms  dets: 1`.*

![YOLO node performance logs](media/aufgabe1_perf_logs.png)

*Terminal output from the YOLO node. Note the transition from `detections/frame~0` (empty scene) to `detections/frame~1` once the person was spawned at frame ~750.*

**Demo video:** ![image](media/aufgabe1_demo.gif)


## Aufgabe 2 — Depth Estimation & 3D Point Cloud

### What it does

A second ROS2 node (`depth_pointcloud/pointcloud_node.py`) that:

- Subscribes to an RGB image, a depth image, and `CameraInfo` (time-synchronized with `message_filters.ApproximateTimeSynchronizer`)
- Back-projects every valid depth pixel to a 3D point in the camera frame using the pinhole model (`x = (u − cx) · z / fx`, similar for `y`)
- Colors every point from the corresponding RGB pixel, packs them into a `PointCloud2` with `x, y, z, rgb` fields
- Fits a plane to the cloud with a custom RANSAC (150 iterations, 5 cm inlier threshold) and splits the cloud into ground inliers vs. obstacles (everything that the plane fit rejects)
- Publishes three topics: `/perception/cloud_full`, `/perception/cloud_ground`, `/perception/cloud_obstacles`

### How to run

Shut down Aufgabe 1 first (`Ctrl+C` each shell, then `pxh> shutdown` in Shell 1).

**Shell 1 — PX4 with depth-equipped drone:**

```bash
cd /root/PX4-Autopilot
make px4_sitl gz_x500_depth
```

This drone has the OakD-Lite sensor (IMX214 RGB + StereoOV7251 depth).

**Shell 2 — bridge RGB, depth, and camera_info:**

```bash
source /opt/ros/jazzy/setup.bash
source /root/ros2_ws/install/setup.bash

ros2 run ros_gz_bridge parameter_bridge \
  /world/default/model/x500_depth_0/link/camera_link/sensor/IMX214/image@sensor_msgs/msg/Image@gz.msgs.Image \
  /depth_camera@sensor_msgs/msg/Image@gz.msgs.Image \
  /camera_info@sensor_msgs/msg/CameraInfo@gz.msgs.CameraInfo \
  --ros-args \
    -r /world/default/model/x500_depth_0/link/camera_link/sensor/IMX214/image:=/camera
```

**Shell 3 — depth pointcloud node:**

```bash
source /opt/ros/jazzy/setup.bash
source /root/ros2_ws/install/setup.bash
ros2 launch depth_pointcloud depth.launch.py \
  rgb_topic:=/camera \
  depth_topic:=/depth_camera \
  camera_info_topic:=/camera_info
```

Once `CameraInfo` arrives the node logs `Got CameraInfo. fx=... fy=... cx=... cy=...` and starts producing clouds. `[cloud]` log lines show the split between ground and obstacles.

**Shell 4 — spawn a person (obstacle) and launch RViz2:**

```bash
gz service -s /world/default/create \
  --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean \
  --timeout 5000 --req 'sdf: "<?xml version=\"1.0\" ?><sdf version=\"1.9\"><include><uri>https://fuel.gazebosim.org/1.0/OpenRobotics/models/Standing person</uri><name>person1</name><pose>4 0 0 0 0 0</pose></include></sdf>"'

rviz2
```

In RViz2:

1. Set **Global Options → Fixed Frame** to `camera_link`
2. Add three **PointCloud2** displays by topic:
    - `/perception/cloud_full` — Color Transformer `RGB8` (shows the colored scene)
    - `/perception/cloud_ground` — Color Transformer `FlatColor`, green
    - `/perception/cloud_obstacles` — Color Transformer `FlatColor`, red
3. Set each display's **Size (m)** to `0.05`

Toggle the displays on/off to compare the raw colored cloud vs. the RANSAC segmentation.

### Results

Depth camera intrinsics from `CameraInfo`: fx = fy = 432.5, cx = 320, cy = 240 (640×480 sensor, ~73° HFOV). After downsampling (stride=4) and clipping to 0.2–20 m, each frame produces ~9300 points. With a standing person at ~4 m range, RANSAC classifies ~9260 points as ground and ~310 points as obstacle (the person's silhouette).

![RViz2 visualization showing RANSAC ground (green) vs obstacle (red) segmentation](media/aufgabe2_rviz_segmentation.png)

*RViz2 with `/perception/cloud_ground` in green and `/perception/cloud_obstacles` in red. The red cluster is the person detected as a non-plane obstacle; the green stripes are the flat ground inliers.*

![Depth pointcloud node logs](media/aufgabe2_perf_logs.png)

*`[cloud]` log lines. `obstacles=0` until the person was spawned, then `obstacles=310`.*

**Demo video:** ![image](media/aufgabe2_demo.gif)

## Docker

A [`Dockerfile`](Dockerfile) is included that extends `erdemuysalx/px4-sitl:latest` with the pinned pip dependencies and builds the ROS2 workspace, so that the whole pipeline runs out of one image without a manual `setup_deps.sh` step.

```bash
# build the base px4-sim image first (see Setup)
docker build -t perception-ex08:latest .
```


## Issues

### Gazebo publishes images with an empty `encoding` field

On PX4 + Gazebo Harmonic, the `sensor_msgs/Image` messages produced by the Gazebo→ROS bridge sometimes have an empty `encoding` string. `cv_bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")` then fails with `Assertion failed !_src.empty()`. Both nodes work around this by checking `msg.encoding in ("", "rgb8")` and using `passthrough` + a manual `cv2.cvtColor(…, RGB2BGR)` in that case.

### Three-way numpy version conflict (ROS2 Jazzy)

Installing Ultralytics on a fresh ROS2 Jazzy container triggers a pinning conflict:

- `cv_bridge` ships compiled against **numpy 1.x** and crashes on numpy 2.x.
- `opencv-python ≥ 4.10` requires **numpy 2.x**.
- `torch ≥ 2.4` requires **numpy 2.x** (older torch is fine with 1.x).
- Newer Ultralytics imports `torch.onnx._internal.exporter.DiagnosticOptions` which only exists in torch ≥ 2.4.

The combination that resolves this cleanly is:

| package         | pinned version | reason                         |
| --------------- | -------------- | ------------------------------ |
| numpy           | < 2            | cv_bridge compatibility        |
| opencv-python   | < 4.10         | last numpy-1.x-compatible line |
| torch           | 2.3.1          | last numpy-1.x-compatible      |
| torchvision     | 0.18.1         | matches torch 2.3              |
| ultralytics     | 8.2.103        | compatible with torch 2.3.x    |
| setuptools      | < 80           | required by colcon             |

`setup_deps.sh` applies these in the correct order.

### Low FPS on Intel Mac & Crashing

Gazebo was rendering at ~1–2 FPS. My old Macbook died twice during this exercise, as I had to allocate quite some RAM to Docker to make it work (10 GB), which at some points proved to be too much and it crashed, so if you are using a weaker machine, patience is reccomende. 
