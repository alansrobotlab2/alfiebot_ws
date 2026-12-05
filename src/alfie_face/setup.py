from setuptools import find_packages, setup

package_name = 'alfie_face'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='alfie',
    maintainer_email='alansrobotlab@gmail.com',
    description='Face recognition (OpenCV YuNet + SFace on the CPU): who is in view, '
                'learned by voice request or from a recognized voice; and pet '
                'recognition (NanoOWL + DINOv2).',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'face_node = alfie_face.face_node:main',
            'pet_node = alfie_face.pet_node:main',
            'fetch_face_models = alfie_face.models:main',
        ],
    },
)
