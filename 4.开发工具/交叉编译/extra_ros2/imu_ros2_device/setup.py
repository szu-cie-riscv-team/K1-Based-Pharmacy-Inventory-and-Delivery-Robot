from setuptools import find_packages, setup

package_name = 'imu_ros2_device'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md', 'UPSTREAM.md']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ayue',
    maintainer_email='xxxx@163.com',
    description='Minimal YB USB IMU angular velocity driver for K1Muse.',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': ['ybimu_driver = imu_ros2_device.ybimu_driver:main'],
    },
)
