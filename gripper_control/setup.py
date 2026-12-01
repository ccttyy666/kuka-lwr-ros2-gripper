from setuptools import setup

package_name = 'gripper_control'
setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='robotics_user',
    maintainer_email='robotics@example.invalid',
    description='Arduino Nano gripper controller with ROS 2 topics, keyboard GUI and logging',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'serial_node = gripper_control.serial_node:main',
        'keyboard_node = gripper_control.keyboard_node:main',
    ]},
)
