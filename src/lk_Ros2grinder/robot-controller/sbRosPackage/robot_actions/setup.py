from setuptools import find_packages, setup

package_name = 'robot_actions'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    # 预编保护：OTA 二进制包里包内业务 .py 已换成 aarch64 .so，必须声明为 package_data，
    # 否则 colcon 的 install 步骤不会把它们搬进 install/<pkg>/lib/python3.x/site-packages，
    # 节点起来就 ImportError。'' = 对所有子包生效（含 robot_actions.servers）。
    package_data={'': ['*.so']},
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='linaro',
    maintainer_email='linaro@example.com',
    description='建图/定位/导航/区域作业 指令包 (四个 Action Server + segment_planner)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'mapping_server = robot_actions.servers.mapping_server:main',
            'loc_server = robot_actions.servers.loc_server:main',
            'nav_server = robot_actions.servers.nav_server:main',
            'region_server = robot_actions.servers.region_server:main',
            'segment_planner = robot_actions.segment_planner:main',
        ],
    },
)
