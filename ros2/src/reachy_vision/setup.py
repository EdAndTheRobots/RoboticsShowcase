from glob import glob

from setuptools import setup

package_name = 'reachy_vision'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='EdAndTheRobots',
    description="Feeds Reachy 2's cameras to machine learning and evaluation code.",
    license='MIT',
    entry_points={
        'console_scripts': [
            'viewer = reachy_vision.viewer:main',
            'live = reachy_vision.live:main',
            'replay = reachy_vision.replay:main',
            'check_bag = reachy_vision.check_bag:main',
            'compare = reachy_vision.compare:main',
            'save_frame = reachy_vision.save_frame:main',
        ],
    },
)
