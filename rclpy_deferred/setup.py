# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
from setuptools import find_packages, setup

setup(
    name='rclpy_deferred', version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/rclpy_deferred']),
        ('share/rclpy_deferred', ['package.xml', 'README.md', '../LICENSE']),
    ],
    package_data={'rclpy_deferred': ['py.typed']},
    install_requires=['setuptools'], zip_safe=False,
    maintainer='Maik Knof', maintainer_email='maik.knof@gmx.de',
    description='Deferred callbacks and tasks on existing ROS 2 Python executors.',
    license='Apache-2.0', extras_require={'test': ['pytest']},
)
