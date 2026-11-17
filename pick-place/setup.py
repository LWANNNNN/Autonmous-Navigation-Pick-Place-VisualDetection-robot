from glob import glob
from setuptools import find_packages, setup

setup(
    name="rpai_pick_place",
    version="0.1.0",
    packages=find_packages(include=["pick_place", "pick_place.*"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/rpai_pick_place"]),
        ("share/rpai_pick_place", ["package.xml"]),
        ("share/rpai_pick_place/configs", glob("configs/*.json")),
        ("share/rpai_pick_place/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools", "numpy>=1.24,<3"],
    extras_require={"vision": ["opencv-contrib-python-headless==4.11.0.86"]},
    python_requires=">=3.10",
    entry_points={"console_scripts": [
        "task_node=pick_place.ros_nodes:task_main",
        "vision_node=pick_place.ros_nodes:vision_main",
        "offline_demo=pick_place.offline:main",
        "perception_demo=pick_place.perception_demo:main",
        "preflight=pick_place.configuration:main",
        "calibrate_points=pick_place.calibration:main",
    ]},
)
