from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'mobile_manipulator'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ] + [
        (os.path.join('share', package_name, folder), glob(folder + '/*.*'))
        for folder in ['description', 'launch', 'rviz', 'config', 'maps', 'worlds', 'meshes']
    ],
    extras_require={"test": ["pytest"]},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='STET302',
    maintainer_email='student@localhost.local',
    description='Indoor mobile manipulation',
    license='All rights reserved',
    entry_points={
        'console_scripts': [
            'start_controllers = mobile_manipulator.start_controllers:main',
            'object_detector = mobile_manipulator.object_detector:main',
            'scan_filter = mobile_manipulator.scan_filter:main',
            'mission_controller = mobile_manipulator.mission_controller:main',
        ],
    },
)
