from setuptools import setup, find_packages

package_name = 'restaurant_task_manager'
setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', ['launch/restaurant.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Robot Maintainer',
    maintainer_email='maintainer@example.com',
    description='Restaurant delivery workflow controller, phase 1 dry run.',
    license='Proprietary',
    entry_points={'console_scripts': [
        'task_manager = restaurant_task_manager.task_manager:main',
    ]},
)
