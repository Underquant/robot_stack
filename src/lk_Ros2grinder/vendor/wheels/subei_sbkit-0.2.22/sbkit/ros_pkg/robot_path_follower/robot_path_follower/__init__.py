"""robot_path_follower — 路径跟随执行端(fork 自 boustrophedon_navigation.path_follower_pid)。

导航与区域作业共用的执行端: 订阅 /global_path 走折线段, 发布 /cmd_vel_auto 驱动底盘。
核心能力:
  * 状态机 — FOLLOW / TURN / TURN_SETTLE / TURN_WAIT / TURN_ADJUST
  * 执行方式 — 导航(nav_server)一次一条"当前位姿→目标点"直线; 区域作业
    (segment_planner)一次一段覆盖路径, 靠 /segment_done 握手推进
  * 停障 — 直行段前方约 3.4m 梯形区(含 0.4m 雷达安装偏置补偿, 见 obstacle_threshold)
    检测到 /tracked_humans 即零速, 状态经 /obstacle_status 上报; 原地转向段不判障;
    8 帧确认停后先锁 15s(RESUME_HOLD_SEC), 期满再走 15 帧恢复确认(≈0.5s)
  * 绕障 — /obstacle_mode: stop(只停障, 默认) / detour(跟踪线横向平移) / off;
    detour 只在 FOLLOW 段生效, 绕不动时退回零速
  * 定位守护 — FOLLOW 期间控制位姿与原始位姿偏差超限即判定位异常并暂停
障碍点按车体系(livox_frame)相对坐标直接使用, 不减机器人位姿。
"""
