#!/usr/bin/env python3
"""远程机器人配置

本文件的 CURRENT_ROBOT 只决定**在哪台车上编译/部署**（prebuild_so.py 借它当 aarch64
编译机），与「这份包适用哪种机型」是两件事，不要混：

    机型 = 车机 config.yaml 的 robot_type，每台各自、**可远程配置**：
        192.168.90.1   → robot_grinder_2h（双头，车机自建热点 AP 地址）
        192.168.1.90   → robot_grinder_2h（双头，与上一行同一台的有线地址）
        192.168.1.112  → robot_grinder_1h（单头）
    上表是各台的**出厂基准**，不是不可变的绑定关系 —— 现场可经 MQTT `configWrite` 的
    `robot_type` 键 / App 机型选择器改写（写回该台 config.yaml 并立即热生效，见
    sbRos/config/__init__.py 的 apply_robot_type）。
    包适用机型 = **构建机本仓库**的声明（build.py:write_firmware_manifest 写进包内
        firmware_manifest.json）：config/models/*.yaml 里的全部 profile 构成白名单
        robot_types，config/config.yaml 的 robot_type 只留作单值、给尚未升级的老固件
        做等值兼容 —— 于是打出来的是**通用包**，一份包通行所有机型。

升级不会改掉车机的机型：install.sh 只在 config.yaml 缺失时才创建，update.sh 在全量同步
之后又把备份里的 config/ 恢复回来，两条路径都不拿包内 config.yaml 覆盖现场配置。
"""

# ── 车机侧安装布局（全车队统一；取值出处见下）──
#   install_dir     主程序       deploy/install.sh §INSTALL_DIR、update.sh §23、uninstall.sh §37、
#                                installer_header.sh §140（ROBOT_INSTALL_DIR 可覆盖）四处一致
#   ros_ws_dir      ROS2 工作区  sbRosPackage 的 colcon 产物，uninstall.sh §20/§106
#                                （path_follower、雷达倾斜矫正都跑在这里）
#                                2026-10-14 迁出数据面：原 <home>/sb/v2.0/ros_ws 与
#                                data/maps/logs（数据面，卸载保留）混放；工作区是程序面
#                                （卸载要删），故改为 <home>/ros_ws，与 hl_ws、ws_livox 同级。
#                                存量车由 update.sh 的 _migrate_ros_ws_legacy 升级时自动搬迁。
#   hl_ws_dir       第三方成品   底盘 grinder_remote / 定位 lightning / 建图，uninstall.sh §28
#   ws_livox_dir    第三方成品   雷达驱动 livox_ros_driver2，uninstall.sh §28
#   usr_local_dir   第三方库     随包 Pangolin / Livox-SDK2，update.sh §1447
#   maps/data/logs  业务数据落点 车机 config.yaml 的 dir_map/dir_data/dir_log 同指这里，
#                                install.sh §341、update.sh §1144
# 这些落点是设备侧常量、与机型/装配/现场无关，故三台车写同一组值；改动必须同步
# 上述 shell 脚本，否则工具侧与车机侧会看错目录（2026-09-30 已在 192.168.90.1 踩过）。
ROBOT_A = {
    "host": "192.168.1.205",
    "port": 22,
    "user": "linaro",
    "password": "linaro",
    "install_dir": "/opt/robot-controller",
    "ros_ws_dir": "/home/linaro/ros_ws",
    "hl_ws_dir": "/home/linaro/hl_ws",
    "ws_livox_dir": "/home/linaro/ws_livox",
    "usr_local_dir": "/usr/local",
    "maps_dir": "/home/linaro/sb/v2.0/maps",
    "data_dir": "/home/linaro/sb/v2.0/data",
    "logs_dir": "/home/linaro/sb/v2.0/logs",
}

ROBOT_B = {
    "host": "192.168.90.1",
    "port": 22,
    "user": "linaro",
    "password": "linaro",
    "install_dir": "/opt/robot-controller",
    "ros_ws_dir": "/home/linaro/ros_ws",
    "hl_ws_dir": "/home/linaro/hl_ws",
    "ws_livox_dir": "/home/linaro/ws_livox",
    "usr_local_dir": "/usr/local",
    "maps_dir": "/home/linaro/sb/v2.0/maps",
    "data_dir": "/home/linaro/sb/v2.0/data",
    "logs_dir": "/home/linaro/sb/v2.0/logs",
}
 
# 工控机（rk3588s / aarch64 / Ubuntu 22.04 / Python 3.10.12 / Cython 3.3.0）
# 只作 aarch64 编译机用：不装生产服务，编译在它的 $HOME/.so-build 下进行。
# 装过 robot-controller 后 wlan0 变热点 sb-ap（192.168.90.1）、wlan1 做 STA 拿局域网地址，
# 故默认走它自己的固定热点地址；连局域网时可改用 wlan1 的 DHCP 地址（会变，先 ping 再填）。
ROBOT_C = {
    "host": "192.168.90.1",
    "port": 22,
    "user": "linaro",
    "password": "linaro",
    "install_dir": "/opt/robot-controller",
    "ros_ws_dir": "/home/linaro/ros_ws",
    "hl_ws_dir": "/home/linaro/hl_ws",
    "ws_livox_dir": "/home/linaro/ws_livox",
    "usr_local_dir": "/usr/local",
    "maps_dir": "/home/linaro/sb/v2.0/maps",
    "data_dir": "/home/linaro/sb/v2.0/data",
    "logs_dir": "/home/linaro/sb/v2.0/logs",
}

CURRENT_ROBOT = ROBOT_C

# ── 静态站（一键安装包 / OTA 包的发布目标）──
# 与上面的车机 SSH 口令同口径：随项目维护，不额外走命令行参数 —— 口令放参数会进
# shell 历史与进程列表。临时换账号仍可用环境变量覆盖：
#   RC_SFTP_HOST / RC_SFTP_USER / RC_SFTP_PASSWORD / RC_SFTP_KEY
# 远端目录注意大写 `Upload`（IIS 区分大小写，写小写直接 404）。
SFTP_PUBLISH = {
    "host": "iot.subei88.com",
    "port": 22,
    "user": "Administrator",
    "password": "Subei2016!@#",
    "remote_dir": "/E:/subei_app/subei_iot_app_z02/wwwroot/Upload/RobotController",
}
