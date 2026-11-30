from setuptools import find_packages, setup

package_name = 'piper_tts_worker'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Registers piper_tts_worker with audio2_play_node as provider "piper"
        ('share/ament_index/resource_index/audio2_stream_tts_workers',
            ['resource/piper']),
    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='R. Kent James',
    maintainer_email='kent@caspia.com',
    description='Piper text-to-speech for audio2_play_node, as a worker',
    license='GPL-3.0-only',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'piper_tts_worker = piper_tts_worker.piper_tts_worker:main',
        ],
    },
)
