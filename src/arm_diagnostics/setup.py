from setuptools import setup

package_name = 'arm_diagnostics'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    install_requires=['setuptools'],
    zip_safe=True,
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/arm_diagnostics']),
        ('share/' + package_name, ['package.xml']),
    ],
    entry_points={
        'console_scripts': [
            'episode_recorder = arm_diagnostics.episode_recorder:main',
            'episode_plot     = arm_diagnostics.episode_plot:main',
        ],
    },
)
