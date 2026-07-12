from setuptools import setup

package_name = 'arm_ik'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'coord_input = arm_ik.coord_input_node:main',
        ],
    },
)
