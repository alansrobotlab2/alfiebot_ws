import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'alfie_senses'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Alan Timm',
    maintainer_email='alansrobotlab@gmail.com',
    description='Whole-body people tracking, object memory and sound events for Alfie',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'fetch_models = alfie_senses.models:main',
            'body_node = alfie_senses.body_node:main',
            'objects_node = alfie_senses.objects_node:main',
            'sound_node = alfie_senses.sound_node:main',
            'senses_node = alfie_senses.senses_node:main',
        ],
    },
)
