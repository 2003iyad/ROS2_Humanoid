from setuptools import setup

package_name = 'traj2'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'approach_input = traj2.approach_node:main',
        ],
    },
)
