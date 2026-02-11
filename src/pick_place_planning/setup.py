"""
setup.py — pick_place_planning
"""

import os
from glob import glob
from setuptools import setup

package_name = "pick_place_planning"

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
    description="Task and motion planning nodes for pick and place",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "task_planner_node = pick_place_planning.task_planner_node:main",
            "motion_planner_node = pick_place_planning.motion_planner_node:main",
            "gripper_controller_node = pick_place_planning.gripper_controller_node:main",
        ],
    },
)
