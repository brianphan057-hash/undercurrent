from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'drone'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
        (os.path.join("share", package_name, "urdf"), glob("urdf/*.xacro")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "worlds"), glob("worlds/*.sdf")),
    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Brian Phan',
    maintainer_email='brianphan057@gmail.com',
    description='ROS 2 nodes, launch files, and URDFs for the tethered/detachable Lifeline ROV.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            "flight_controller = drone.flight_controller:main",
            "thrusters = drone.thrusters:main",
            "sensors = drone.sensors:main",
            "thermal_monitoring = drone.thermal_monitoring:main",
            "tether_latch = drone.tether_latch:main",
            "autonomy_node = drone.autonomy_node:main",
            "camera = drone.camera:main",
            "sonar = drone.sonar:main",
            "buoy_link_node = drone.buoy_link_node:main",
        ],
    },
)