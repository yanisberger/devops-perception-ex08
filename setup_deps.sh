#!/usr/bin/env bash
# Convenience script that installs all Python dependencies inside the running
# px4-sim container in the correct pinned versions.
#
# Usage (from the host):
#   docker cp setup_deps.sh px4_sitl:/root/
#   docker exec -it px4_sitl bash /root/setup_deps.sh
#
# Or run the commands below manually inside a container shell.
#
# These pins solve a three-way numpy conflict between cv_bridge (needs
# numpy 1.x), OpenCV (versions >=4.10 need numpy 2.x), and torch (versions
# >=2.4 need numpy 2.x). See README "Issues" for full context.

set -euo pipefail

echo "[1/5] Installing numpy<2 ..."
pip install --break-system-packages --ignore-installed "numpy<2"

echo "[2/5] Installing OpenCV (numpy-1.x compatible) ..."
pip install --break-system-packages --ignore-installed \
    "opencv-python<4.10" \
    "opencv-python-headless<4.10"

echo "[3/5] Installing PyTorch 2.3.1 CPU ..."
pip install --break-system-packages \
    torch==2.3.1 torchvision==0.18.1 \
    --index-url https://download.pytorch.org/whl/cpu

echo "[4/5] Installing Ultralytics 8.2.103 ..."
pip install --break-system-packages "ultralytics==8.2.103"

echo "[5/5] Pinning setuptools<80 for colcon ..."
pip install --break-system-packages --ignore-installed "setuptools<80"

echo ""
echo "=== Verification ==="
python3 -c "import numpy, torch, torchvision, cv2; \
    from ultralytics import YOLO; \
    from cv_bridge import CvBridge; \
    print(f'numpy {numpy.__version__}'); \
    print(f'torch {torch.__version__}'); \
    print(f'torchvision {torchvision.__version__}'); \
    print(f'opencv {cv2.__version__}'); \
    print('cv_bridge OK'); \
    print('ultralytics OK')"

echo ""
echo "All dependencies installed. Now build the workspace:"
echo "  cd /root/ros2_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install"
