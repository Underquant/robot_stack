from setuptools import setup

package_name = 'robot_path_follower'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    # 预编保护：OTA 二进制包里包内业务 .py 已换成 aarch64 .so，必须声明为 package_data，
    # 否则 colcon 的 install 步骤不会把它们搬进 install/<pkg>/lib/python3.x/site-packages，
    # 节点起来就 ImportError。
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
    description='路径跟随执行端 (fork 自 boustrophedon_navigation.path_follower_pid)',
    license='MIT',
    entry_points={
        'console_scripts': [
            # 注意: 入口名刻意不带 _pid 后缀, 以便 start.sh 用 pkill -f path_follower_pid
            # 精准停掉第三方的旧执行端, 不误伤本节点
            'path_follower = robot_path_follower.path_follower:main',
        ],
    },
)
