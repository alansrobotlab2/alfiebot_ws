from glob import glob

from setuptools import find_packages, setup

package_name = 'alfie_nav'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/behavior_trees', glob('behavior_trees/*.xml')),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='alfie',
    maintainer_email='alansrobotlab@gmail.com',
    description='RTAB-Map SLAM/localization and Nav2 for Alfie.',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'view_frame = alfie_nav.view_frame_node:main',
        'nav_head = alfie_nav.nav_head_node:main',
        'explore = alfie_nav.explore_node:main',
        'guard = alfie_nav.guard_node:main',
        'nav_helpers = alfie_nav.nav_helpers:main',
        'map_filter = alfie_nav.map_filter_node:main',
    ]},
)
