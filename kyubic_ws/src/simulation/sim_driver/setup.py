import os
from glob import glob
from setuptools import find_packages, setup

package_name = "sim_driver"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Elegantwolf",
    maintainer_email="kyutech.robosub@gmail.com",
    description="OceanSim <-> KYUBIC simulation driver",
    license="Apache License 2.0",
    entry_points={
        "console_scripts": [
            "sim_driver = sim_driver.sim_driver:main",
            "depth_yaw_test = sim_driver.depth_yaw_test:main",
            "mission_test = sim_driver.mission_test:main",
            "depth_odometry_2025_07 = sim_driver.depth_odometry_2025_07:main",
            "mission_replay = sim_driver.mission_replay:main",
        ],
    },
)
