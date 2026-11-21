from setuptools import find_packages, setup

package_name = 'mako_safety_core'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='seniorproject26',
    maintainer_email='seniorproject26@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
		'mako_safety_core = mako_safety_core.mako_safety_core:main',
                'geometric_safety_monitor_node = mako_safety_core.geometric_safety_monitor_node:main',
                'deterministic_constraint_evaluator_node = mako_safety_core.deterministic_constraint_evaluator_node:main',
                'fp8000_proximity_warning_node = mako_safety_core.fp8000_proximity_warning_node:main',
                'fp8000_proximity_state_marker_node = mako_safety_core.fp8000_proximity_state_marker_node:main',
        ],
    },
)
