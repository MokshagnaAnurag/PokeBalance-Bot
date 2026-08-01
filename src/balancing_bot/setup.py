from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'balancing_bot'

data_files = [
    ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
    ('share/' + package_name, ['package.xml']),
    (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    (os.path.join('share', package_name, 'resource'), glob('resource/*.urdf')),
    (os.path.join('share', package_name, 'resource'), glob('resource/*.rviz')),
    (os.path.join('share', package_name, 'worlds'), glob('worlds/*.wbt')),
    (os.path.join('share', package_name, 'worlds'), glob('worlds/*.world')),
]

# Add all meshes recursively
mesh_dir = 'resource/robot_assets/meshes'
for (path, directories, filenames) in os.walk(mesh_dir):
    # path is 'resource/robot_assets/meshes'
    # we want it to install to 'share/balancing_bot/resource/robot_assets/meshes'
    dest_dir = os.path.join('share', package_name, path)
    data_files.append((dest_dir, [os.path.join(path, f) for f in filenames]))

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=data_files,
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@todo.todo',
    description='Standalone Balancing Robot',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'controller = balancing_bot.controller:main',
            'gazebo_pid_controller = balancing_bot.gazebo_pid_controller:main',
            'web_bridge = balancing_bot.web_bridge:main'
        ],
    },
)
