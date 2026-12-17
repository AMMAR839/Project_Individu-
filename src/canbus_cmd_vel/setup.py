4from glob import glob

from setuptools import find_packages, setup

package_name = 'canbus_cmd_vel'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nvidia',
    maintainer_email='nvidia@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'canbus_cmd_vel = canbus_cmd_vel.canbus_cmd_vel_node:main',
            'keyboard_manual = canbus_cmd_vel.keyboard_manual:main',
            'joystick_manual = canbus_cmd_vel.joystick_manual:main',
            'joystick_modes = canbus_cmd_vel.joystick_modes:main',
        ],
    },
)
