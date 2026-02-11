"""
setup.py — pick_place_perception
"""

import os
from glob import glob
from setuptools import setup

package_name = "pick_place_perception"

setup(
    name=package_name,
    version="1.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Robotics Engineer",
    maintainer_email="engineer@robotics.dev",
    description="Perception nodes for vision-based pick and place",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "camera_node = pick_place_perception.camera_node:main",
            "perception_node = pick_place_perception.perception_node:main",
            "tf_broadcaster = pick_place_perception.tf_broadcaster:main",
        ],
    },
)
