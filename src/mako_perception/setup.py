from setuptools import find_packages, setup

package_name = 'mako_perception'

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
		'mock_pose_publisher = mako_perception.mock_pose_publisher:main',
                'simulated_pointer_pose_node = mako_perception.simulated_pointer_pose_node:main',
        ],
    },
)
