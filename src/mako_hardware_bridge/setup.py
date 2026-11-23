import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'mako_hardware_bridge'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.urdf')),
        (os.path.join('share', package_name, 'meshes'), glob('meshes/*.ply')),
        (os.path.join('share', package_name, 'config'), glob('config/*.json') + glob('config/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='seniorproject26',
    maintainer_email='seniorproject26@todo.todo',
    description='Hardware bridge and visualization nodes for Mako safety system',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mako_viz_node = mako_hardware_bridge.mako_viz_node:main',
            'esp32_watchdog_node = mako_hardware_bridge.esp32_watchdog_node:main',
            'mako_drift_node = mako_hardware_bridge.mako_drift_node:main',
            'femur_tf_publisher = mako_hardware_bridge.femur_tf_publisher:main',
            'femur_interactive_node = mako_hardware_bridge.femur_interactive_node:main',
            'fp8000_replay_node = mako_hardware_bridge.fp8000_replay_node:main',
            'fp8000_live_node = mako_hardware_bridge.fp8000_live_node:main',
            'fp8000_live_femur_node = mako_hardware_bridge.fp8000_live_femur_node:main',
            'fp8000_registration_test_node = mako_hardware_bridge.fp8000_registration_test_node:main',
            'fp8000_surface_distance_node = mako_hardware_bridge.fp8000_surface_distance_node:main',
            'fp8000_resection_plane_node = mako_hardware_bridge.fp8000_resection_plane_node:main',
            'fp8000_corridor_evaluator_node = mako_hardware_bridge.fp8000_corridor_evaluator_node:main',
        ],
    },
)
