from setuptools import find_packages, setup

package_name = 'audio2_kitten_tts'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Registers kitten_tts_worker with audio2_play_node as provider "kitten-tts"
        ('share/ament_index/resource_index/audio2_stream_tts_workers',
            ['resource/kitten-tts']),
    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='R. Kent James',
    maintainer_email='kent@caspia.com',
    description='KittenTTS text-to-speech for audio2_play_node, as a worker or a web server',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'kitten_tts_server = audio2_kitten_tts.kitten_tts_server:ros_main',
            'kitten_tts_worker = audio2_kitten_tts.kitten_tts_worker:main',
        ],
    },
)
