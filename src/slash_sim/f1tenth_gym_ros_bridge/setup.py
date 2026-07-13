from setuptools import find_packages, setup

package_name = "f1tenth_gym_ros_bridge"

setup(
    name=package_name,
    version="0.0.1",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/spielberg_battle_rviz.launch.py"]),
        ("share/" + package_name + "/rviz", ["rviz/spielberg_battle.rviz"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="wjh",
    maintainer_email="wjh@localhost",
    description="ROS 2 bridge for f1tenth_gym and battle_fast2.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "f1tenth_gym_bridge = f1tenth_gym_ros_bridge.gym_bridge_node:main",
        ],
    },
)
