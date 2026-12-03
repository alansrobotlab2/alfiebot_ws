from setuptools import find_packages, setup

package_name = 'alfie_tts'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    package_data={'alfie_tts.libra_tts': ['LICENSE', 'VENDORED.md']},
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'venv-packages.txt']),
    ],
    install_requires=['setuptools', 'sounddevice'],
    zip_safe=False,
    maintainer='alfie',
    maintainer_email='alansrobotlab@gmail.com',
    description="Alfie's voice: Libra TTS (vendored, GPU) streamed to the reSpeaker speaker, with per-reply styles and sound tags. Needs a one-time `ros2 run alfie_tts setup_venv`.",
    license='Apache-2.0',
    # tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'alfietts = alfie_tts.speech:main',
            'setup_venv = alfie_tts.setup_venv:main',
        ],
    },
)
