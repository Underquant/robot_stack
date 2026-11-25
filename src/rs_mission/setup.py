import os
from glob import glob
from setuptools import setup, find_packages
pkg = 'rs_mission'
setup(name=pkg, version='0.1.0', packages=find_packages(exclude=['test']),
    data_files=[('share/ament_index/resource_index/packages', ['resource/' + pkg]),
        ('share/' + pkg, ['package.xml']),
        (os.path.join('share', pkg, 'missions'), glob('missions/*')),
    ],
    install_requires=['setuptools'], zip_safe=True, tests_require=['pytest'],
    entry_points={'console_scripts': [
            'mission_manager = rs_mission.mission_manager:main',
    ]})
