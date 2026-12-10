from setuptools import find_packages, setup

package_name = 'alsa_gain'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='R. Kent James',
    maintainer_email='kent@caspia.com',
    description='Set gain on audio sources and sinks using alsa controls',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'alsa_gain = alsa_gain.alsa_gain:main',
            'reset_control = alsa_gain.reset_control:main',
            'level_meter = alsa_gain.level_meter:main',
        ],
    },
)
