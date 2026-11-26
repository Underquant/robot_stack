import os
from glob import glob
from setuptools import setup, find_packages
pkg = 'rs_coverage'
setup(name=pkg, version='0.1.0', packages=find_packages(exclude=['test']),
    data_files=[('share/ament_index/resource_index/packages', ['resource/' + pkg]),
        ('share/' + pkg, ['package.xml']),
        (os.path.join('share', pkg, 'config'), glob('config/*')),
        (os.path.join('share', pkg, 'launch'), glob('launch/*')),
    ],
    install_requires=['setuptools'], zip_safe=True, tests_require=['pytest'],
    entry_points={'console_scripts': [
        'coverage_node = rs_coverage.coverage_node:main',
        'plan_preview = rs_coverage.preview:main',
    ]})
