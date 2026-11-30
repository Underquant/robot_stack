"""机型专属实现的归宿 —— 通用库与新主控之间的隔离层。

`sbkit/ros` 的通用骨架（lifecycle / bridge / action / gridmap / config / 通用 state）
对任何机型都成立；而上装话题表、上装状态字段、变频与作业工具只在某一类机型上成立，
属**机型业务**，应放 `vendors/<机型>/`，不进通用骨架。

当前状态：目录与同步接线（sync.manifest.json 的 `ros_vendor` 条目）已就绪，
物理迁移待 Ros2 侧编译 + 实车回归后按同目录 `README.md` 的 6 步执行 ——
只挪位置、不改字面量，故 Ros2 与现场协议零变更。
"""
