import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'robot_perception'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),

        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/models', glob('models/*')),
        (os.path.join('share', package_name, 'launch'),
         glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='orin',
    maintainer_email='neuronai2025@gmail.com',
    description='Robot perception pipeline (YOLO + Depth + Memory)',
    license='TODO',
    entry_points={
        'console_scripts': [
            'yolo_node = robot_perception.yolo_detect.yolo_node:main',
            'yolo_depth_node = robot_perception.yolo_detect.yolo_depth_node:main',
            'semantic_object_memory = robot_perception.yolo_detect.semantic_object_memory:main',
            'nav2_object_goal = robot_perception.yolo_detect.nav2_object_goal_node:main',
            'vector_memory_node = robot_perception.yolo_detect.vector_memory_node:main',
            'nav2_object_query_goal = robot_perception.yolo_detect.nav2_object_query_goal_node:main',
        ],
    },
)