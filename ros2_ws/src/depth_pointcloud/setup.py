from setuptools import find_packages, setup

package_name = "depth_pointcloud"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/launch", ["launch/depth.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Yanis Berger",
    maintainer_email="yanis@example.com",
    description="RGB-D point cloud + RANSAC ground segmentation ROS2 node (Ex08).",
    license="MIT",
    entry_points={
        "console_scripts": [
            "pointcloud_node = depth_pointcloud.pointcloud_node:main",
        ],
    },
)
