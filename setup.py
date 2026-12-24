from glob import glob
from setuptools import setup

package_name = "obstacle_avoider"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Vineet Pal",
    maintainer_email="puneetpal15@gmail.com",
    description="Simple LaserScan-based obstacle avoidance for ROS 2",
    license="MIT",
    entry_points={
        "console_scripts": [
            "avoider = obstacle_avoider.avoider_node:main",
            "sim_world = obstacle_avoider.sim_world:main",
        ],
    },
)
