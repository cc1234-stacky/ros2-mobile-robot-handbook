from glob import glob
import os
from setuptools import find_packages, setup

package_name = "smartcar_bringup"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(include=[package_name, f"{package_name}.*"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/launch", glob("launch/*.launch.py")),
        (f"share/{package_name}/config", glob("config/*.yaml")),
        (f"share/{package_name}/urdf", glob("urdf/*.urdf")),
        (f"share/{package_name}/mechanical", glob("mechanical/*.stl")),
        (f"share/{package_name}/src", glob("src/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="c",
    maintainer_email="cc1234-stacky@users.noreply.github.com",
    description="ROS 2 Humble bringup and multimodal control nodes for SmartCar mobile robot.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "serial_bridge_node = smartcar_bringup.entrypoints:serial_bridge_main",
            "vision_lane_detector = smartcar_bringup.entrypoints:vision_detector_main",
            "vision_3d_mapper_node = smartcar_bringup.entrypoints:vision_3d_mapper_main",
            "pid_track_avoid_node = smartcar_bringup.entrypoints:pid_controller_main",
        ],
    },
)
