"""robot_path_follower — 路径跟随执行端 (fork 自 boustrophedon_navigation.path_follower_pid)

导航与区域作业**共用**的执行端: 订阅 /global_path 走折线段, 发布 /cmd_vel_auto 驱动底盘。
  * 导航(nav_server)    — 一次发一条"当前位姿→目标点"的直线路径
  * 区域作业(segment_planner) — 一次发一段覆盖路径, 靠 /segment_done 握手推进下一段
  * 停障 — 直行段前方约 3.4m 梯形区(已含 0.4m 雷达安装偏置补偿, 见 path_follower
    的 obstacle_threshold)检测到 /tracked_humans 障碍即零速; **原地转向(GO_TURN/TURN)
    自 2026-10-16 起不判障**(曾于 2026-09-27 改判全向圆形区, 半径 = 本机半宽 + 行人半径
    + 余量 ≈1.54m, 见 path_follower._check_obstacle_turn —— 实现保留, 未接入), 状态经
    /obstacle_status 上报;
    8 帧确认停后, 先从**停障那一刻**起锁 15s(RESUME_HOLD_SEC)一律不判无障, 期满才走
    原有的 15 帧恢复确认(≈0.5s) —— 防判断太快导致停-走-停反复; 与障碍何时消失无关,
    人站车前 30s 才走则人一走 0.5s 即复走;
    障碍点按**车体系**(livox_frame)相对坐标直接使用, 不减机器人位姿 —— 2026-09-27 修,
    此前按世界系比较导致判定恒不命中, 现场表现为「人在 2m 内不停车」
  * 避障模式 — 订阅 /obstacle_mode: stop(只停障, 默认) / detour(绕障) / off(停障关)。
    **2026-10-16 起重新放行 detour** —— 2026-09-27 曾锁定「只停障」; detour 走
    _update_detour(跟踪线横向平移绕行人), **只在 FOLLOW 段生效**, 绕不动(距段尾太近/
    障碍过宽/绕行超时/障碍已贴车)退回零速; /obstacle_status 的 detour_supported
    按障碍源有无如实上报(App 侧尚未加回绕障选项, 先在车机用 ros2 topic pub 验证)
  * 障碍源 human_tracker_ros2 缺失时 try/except 降级: 不停障, 但路径跟踪不受影响

与上游 (boustrophedon_navigation) 的关系见同目录 path_follower.py 的文件头 docstring。
"""
