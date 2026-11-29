import os
from setuptools import find_packages, setup

package_name = 'line_follower_sim'


def collect_data_files(directories):
    """Recursively collect non-empty asset directories preserving relative layout."""
    collected = []
    for base_dir in directories:
        if not os.path.isdir(base_dir):
            continue
        for root, _, files in os.walk(base_dir):
            if not files:
                continue
            target_dir = os.path.join('share', package_name, root)
            file_paths = [os.path.join(root, fname) for fname in sorted(files)]
            collected.append((target_dir, file_paths))
    return collected


data_files = [
    ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
    ('share/' + package_name, ['package.xml']),
]
data_files.extend(
    collect_data_files(['launch', 'urdf', 'worlds', 'models', 'config', 'rviz'])
)

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=data_files,
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Evan D. Siever',
    maintainer_email='evandsiever@gmail.com',
    description='Dockerized ROS 2 Humble Gazebo simulation for a vision-based line follower robot.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'line_detector = line_follower_sim.line_detector_node:main',
            'pid_controller = line_follower_sim.pid_controller_node:main',
            'telemetry_logger = line_follower_sim.telemetry_logger_node:main',
        ],
    },
)
