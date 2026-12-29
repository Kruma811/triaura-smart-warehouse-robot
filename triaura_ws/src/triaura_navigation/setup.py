from setuptools import find_packages, setup

package_name = 'triaura_navigation'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/doorway.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='TRIAURA',
    maintainer_email='todo@example.com',
    description='TRIAURA doorway detection and crossing with the LiDAR',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': ['doorway_node = triaura_navigation.doorway_node:main'],
    },
)
