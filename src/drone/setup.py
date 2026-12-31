from glob import glob
import os
from setuptools import find_packages, setup

package_name = "drone"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "urdf"), glob("urdf/*")),
        (os.path.join("share", package_name, "worlds"), glob("worlds/*")),
        (os.path.join("share", package_name, "rviz"), glob("rviz/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Brian Phan",
    maintainer_email="brianphan057@gmail.com",
    description="ROS 2 nodes, launch files, and URDFs for the tethered/detachable Lifeline ROV.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "autonomy_node = drone.autonomy_node:main",
            "buoy_link_node = drone.buoy_link_node:main",
            "camera = drone.camera:main",
            "flight_controller = drone.flight_controller:main",
            "sensors = drone.sensors:main",
            "sensor_viewer = drone.sensor_viewer:main",
            "sonar = drone.sonar:main",
            "tether_latch = drone.tether_latch:main",
            "thermal_monitoring = drone.thermal_monitoring:main",
            "thrusters = drone.thrusters:main",
        ],
    },
)
