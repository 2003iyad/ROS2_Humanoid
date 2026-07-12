from setuptools import setup

package_name = 'arm_trajectory'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    install_requires=['setuptools'],
    zip_safe=True,
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/arm_trajectory']),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/trajectory.launch.py',
                                               'launch/trajectory_gui.launch.py']),
    ],
    entry_points={
        'console_scripts': [
            'traj_gen  = arm_trajectory.traj_gen_node:main',
            'traj_exec = arm_trajectory.traj_exec_node:main',
            'traj_gui  = arm_trajectory.traj_gui_node:main',
        ],
    },
)
