from setuptools import setup

package_name = 'arm_teleop'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'joint_input = arm_teleop.joint_input_node:main',
            'angle_monitor = arm_teleop.angle_monitor_node:main',
        ],
    },
)
