import os
from glob import glob
from setuptools import setup, find_packages
pkg = 'rs_app_bridge'
setup(name=pkg, version='0.1.0', packages=find_packages(exclude=['test']),
    data_files=[('share/ament_index/resource_index/packages', ['resource/' + pkg]),
        ('share/' + pkg, ['package.xml']),
        (os.path.join('share', pkg, 'config'), glob('config/*')),
    ],
    install_requires=['setuptools'], zip_safe=True, tests_require=['pytest'],
    entry_points={'console_scripts': [
        'app_bridge = rs_app_bridge.main:main',
        'user_admin = rs_app_bridge.user_admin:main',
    ]})
