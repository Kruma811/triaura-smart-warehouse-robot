from setuptools import find_packages, setup

package_name = 'triaura_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/control.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='TRIAURA',
    maintainer_email='todo@example.com',
    description='TRIAURA control node: obstacle avoidance and safe manual driving',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': ['control_node = triaura_control.control_node:main'],
    },
)