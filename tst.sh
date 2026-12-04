#!/bin/bash
set -euo pipefail

echo "=== 开始获取所有 ros2 节点 ==="
NODES=$(ros2 node list)

if [ -z "$NODES" ]; then
    echo "没有找到任何 ROS2 节点，退出"
    exit 0
fi

echo "$NODES" | while read -r node; do
    if [ -z "$node" ]; then
        continue
    fi
    echo "尝试 shutdown 生命周期节点: $node"
    # 这里加 || true，防止普通非生命周期节点报错导致脚本中断
    ros2 lifecycle set "$node" shutdown || true
done

echo "=== 全部执行完毕 ==="
