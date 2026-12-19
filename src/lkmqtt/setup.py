from setuptools import find_packages, setup

package_name = 'lkmqtt'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    # 包内业务 .py 可能被预编译成 .so，需声明为 package_data 否则 install 不搬运
    package_data={'': ['*.so', 'bridge.json']},
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name, ['bridge.json']),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='linaro',
    maintainer_email='linaro@example.com',
    description='机器人端 MQTT 平台收发 + ROS2 桥接节点（RRPC 指令通道 + robot/* 上行主题）',
    license='MIT',
    entry_points={
        'console_scripts': [
            'mqtt_receiver_node = lkmqtt.receiver_node:main',
        ],
    },
)
