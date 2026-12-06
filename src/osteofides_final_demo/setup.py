from setuptools import find_packages, setup

package_name = 'osteofides_final_demo'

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
    maintainer='mimahgoub',
    maintainer_email='mmahgoub2012@fau.edu',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'sliver_measurement = osteofides_final_demo.sliver_measurement:main',
            'fp8000_resection_plane_node = osteofides_final_demo.fp8000_resection_plane_node:main',
            'fp8000_reference_hud = osteofides_final_demo.fp8000_reference_hud:main',
            'fp8000_live_node = osteofides_final_demo.fp8000_live_node:main',
            'fp8000_registration_test_node = osteofides_final_demo.fp8000_registration_test_node:main',
        ],
    },
)
