from setuptools import setup

package_name = 'arm_debug'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='student',
    maintainer_email='student@example.com',
    description='Interactive Dynamixel debug console for the arm (torque, read, move, velocity).',
    license='MIT',
    entry_points={
        'console_scripts': [
            'servo_debug = arm_debug.servo_debug:main',
        ],
    },
)
