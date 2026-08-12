from setuptools import setup

package_name = 'recordings'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    install_requires=['setuptools'],
    zip_safe=True,
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/recordings']),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/recordings.launch.py']),
    ],
    entry_points={
        'console_scripts': [
            'recorder = recordings.recorder_node:main',
            'player   = recordings.player_node:main',
            'gui      = recordings.gui_node:main',
            'plotter  = recordings.plot_node:main',
            'runplot  = recordings.run_plot:main',
        ],
    },
)
