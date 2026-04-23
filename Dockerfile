# Perception Ex08 - Dockerfile
#
# Extends the provided px4-sim base image (ROS2 Jazzy + Gazebo Harmonic + PX4
# SITL pre-built) with the Python dependencies needed for the YOLO detection
# node and the depth-to-pointcloud node.
#
# The base image is built locally from https://github.com/erdemuysalx/px4-sim
# (run `./build.sh --all` there first so `erdemuysalx/px4-sitl:latest` exists).
#
# Build:
#   docker build -t perception-ex08:latest .
#
# Run:
#   docker compose -f docker-compose.yml up -d        # uses the original px4-sim compose
#   # or run this image directly with the same ports/volumes as the base image.

FROM erdemuysalx/px4-sitl:latest

# --------------------------------------------------------------------------
# Python dependencies
# --------------------------------------------------------------------------
# The numpy / torch / opencv version pins below are the combination that works
# together on ROS2 Jazzy in this environment. See README "Known issues".
#   - numpy<2       : needed by cv_bridge (compiled against numpy 1.x)
#   - opencv<4.10   : last version that supports numpy 1.x
#   - torch 2.3.1   : last torch that officially supports numpy 1.x
#   - ultralytics 8.2.103 : stable version compatible with torch 2.3.x
# --------------------------------------------------------------------------

# numpy 1.x (must come first so later installs don't pull in numpy 2.x)
RUN pip install --break-system-packages --ignore-installed "numpy<2"

# OpenCV pinned to numpy-1.x-compatible version
RUN pip install --break-system-packages --ignore-installed \
        "opencv-python<4.10" \
        "opencv-python-headless<4.10"

# PyTorch CPU-only (we have no GPU in this container)
RUN pip install --break-system-packages \
        torch==2.3.1 torchvision==0.18.1 \
        --index-url https://download.pytorch.org/whl/cpu

# Ultralytics YOLO + transitive deps (tqdm, pandas, etc.)
RUN pip install --break-system-packages "ultralytics==8.2.103"

# setuptools<80 so colcon's python-build works on this image
RUN pip install --break-system-packages --ignore-installed "setuptools<80"

# --------------------------------------------------------------------------
# Workspace
# --------------------------------------------------------------------------
COPY ros2_ws /root/ros2_ws

# Build the workspace on top of the base ROS2 Jazzy install
SHELL ["/bin/bash", "-lc"]
RUN source /opt/ros/jazzy/setup.bash && \
    cd /root/ros2_ws && \
    colcon build --symlink-install

# Source the overlay in every interactive shell
RUN echo "source /opt/ros/jazzy/setup.bash" >> /root/.bashrc && \
    echo "source /root/ros2_ws/install/setup.bash" >> /root/.bashrc

# The base image already declares ports, volumes, and entrypoint (NoVNC,
# supervisord, etc.) - we just add our pip deps + ROS2 overlay on top.
