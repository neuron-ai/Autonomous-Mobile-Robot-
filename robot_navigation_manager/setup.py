from setuptools import setup

package = "robot_navigation_manager"
setup(
    name=package,
    version="0.1.0",
    packages=[package],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package]),
        ("share/" + package, ["package.xml"]),
    ],
    entry_points={"console_scripts": [
        "motion_supervisor = robot_navigation_manager.supervisor:main",
        "navigation_manager = robot_navigation_manager.navigation:main",
    ]},
)
