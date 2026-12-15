from glob import glob

from setuptools import find_packages, setup

package_name = 'alfie_gestures'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        # A read-only copy: the nodes read and the editor writes the source
        # tree's clips/ (library.py); this is the fallback without one.
        ('share/' + package_name + '/clips', glob('clips/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='alfie',
    maintainer_email='alansrobotlab@gmail.com',
    description='Expressive gestures and idle arm postures for Alfie: clip library, '
                'player (gesture_node) and the editor backend for its Foxglove panel.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'gesture_node = alfie_gestures.gesture_node:main',
            'gesture_editor = alfie_gestures.editor.editor_node:main',
        ],
    },
)
