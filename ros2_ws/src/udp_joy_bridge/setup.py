from setuptools import find_packages, setup

package_name = 'udp_joy_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ubuntu',
    maintainer_email='ubuntu@example.com',
    description='Receive DualShock 4 input from Windows over UDP and publish /joy.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'udp_joy_node = udp_joy_bridge.udp_joy_node:main',
            'udp_imu_node = udp_joy_bridge.udp_imu_node:main',
        ],
    },
)
