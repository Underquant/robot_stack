import os
from glob import glob
from setuptools import find_packages, setup

pkg = 'rs_navigation'
setup(
    name=pkg, version='0.3.0', packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + pkg]),
        ('share/' + pkg, ['package.xml']),
        (os.path.join('share', pkg, 'config'), glob('config/*')),
        (os.path.join('share', pkg, 'launch'), glob('launch/*')),
        (os.path.join('share', pkg, 'behavior_trees'), glob('behavior_trees/*')),
    ],
    install_requires=['setuptools'], zip_safe=True, tests_require=['pytest'],
    entry_points={'console_scripts': [
        'coverage_node = rs_navigation.ros.coverage_node:main',
        'plan_preview = rs_navigation.coverage.preview:main',
        'twist_relay = rs_navigation.ros.twist_relay:main',
    ]})
