from glob import glob

from setuptools import find_packages, setup

package_name = 'path_planning'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        (
            'share/' + package_name,
            ['package.xml'],
        ),
        (
            'share/' + package_name + '/maps',
            glob('maps/*'),
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sai5538s',
    maintainer_email='sai5538s@todo.todo',
    description='ROS 2 Path Planning component for SwachBot.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'path_planning_node = path_planning.path_planning_node:main',
        ],
    },
)
