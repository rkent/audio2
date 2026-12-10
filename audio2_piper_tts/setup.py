from setuptools import find_packages, setup

package_name = 'audio2_piper_tts'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Registers the piper_tts_worker program with audio2_play_node as provider "piper"
        ('share/ament_index/resource_index/audio2_stream_tts_workers',
            ['resource/piper']),
    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='R. Kent James',
    maintainer_email='kent@caspia.com',
    description='Piper text-to-speech for audio2_play_node, as a worker or a web server',
    license='GPL-3.0-or-later',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'piper_tts_server = audio2_piper_tts.piper_tts_server:ros_main',
            'piper_tts_worker = audio2_piper_tts.piper_tts_worker:main',
        ],
    },
)
