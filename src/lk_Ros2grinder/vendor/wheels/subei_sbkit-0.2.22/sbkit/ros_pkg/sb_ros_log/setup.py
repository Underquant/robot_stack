from setuptools import setup

package_name = 'sb_ros_log'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    # 预编保护：OTA 二进制包里包内业务 .py 已换成 aarch64 .so，必须声明为 package_data，
    # 否则 colcon 的 install 步骤不会把它们搬进 install/<pkg>/lib/python3.x/site-packages。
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
    description='rclpy 日志统一入口 (robot_actions / robot_path_follower 共用)',
    license='MIT',
    # 纯库包: 无 console_scripts, 只有被 import 的模块
)
