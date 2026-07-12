from setuptools import setup

package_name = 'arm_hardware'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'arm_driver = arm_hardware.arm_driver:main',
            'fake_driver = arm_hardware.fake_driver:main',
            'servo_monitor = arm_hardware.servo_monitor:main',
        ],
    },
)
