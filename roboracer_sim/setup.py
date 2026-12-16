import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'roboracer_sim'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    scripts=['scripts/plot_controller_comparison'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
        (os.path.join('share', package_name, 'meshes'),
         ['../models/rally_track/meshes/centerline.stl']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='developer',
    maintainer_email='franczakpawel@outlook.com',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'wall_pid_controller = roboracer_sim.wall_pid_controller:main',
            'line_follower_pure_pursuit = roboracer_sim.line_follower_pure_pursuit:main',
            'evaluate_controller = roboracer_sim.evaluate_controller:main',
            'evaluate_controller_trials = roboracer_sim.evaluate_controller_trials:main',
            'line_follower_stanley = roboracer_sim.line_follower_stanley:main',
            'speed_sweep_controller = roboracer_sim.speed_sweep_controller:main',
            'plot_controller_telemetry = roboracer_sim.plot_controller_telemetry:main',
            'plot_controller_speed_sweeps = roboracer_sim.plot_controller_speed_sweeps:main',
            # 'camera_line_detector = roboracer_sim.camera_line_detector:main',
            'line_follower_pure_pursuit_DW = roboracer_sim.line_follower_pure_pursuit_DW:main',
        ],
    },
)
