import os
from glob import glob
from setuptools import setup, find_packages
pkg = 'rs_simulation'
setup(name=pkg, version='0.1.0', packages=find_packages(exclude=['test']),
    data_files=[('share/ament_index/resource_index/packages', ['resource/' + pkg]),
        ('share/' + pkg, ['package.xml']),
        (os.path.join('share', pkg, 'launch'), glob('launch/*')),
        (os.path.join('share', pkg, 'worlds'), glob('worlds/*')),
        (os.path.join('share', pkg, 'config'), glob('config/*')),
        (os.path.join('share', pkg, 'scripts'), glob('scripts/*')),
    ],
    install_requires=['setuptools'], zip_safe=True, tests_require=['pytest'],
    entry_points={'console_scripts': [
        'ground_truth_localizer = rs_simulation.ground_truth_localizer:main',
    ]})
