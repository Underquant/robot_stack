#!/bin/bash
# 给本地的 deploy/rebuild_ws.py 轮询用：输出 key=value 行，本地据此画进度条
# 分母取自 $W/.pkgtotal（上一次成功编译后由 rebuild_ws.sh 写入），没有就只报已编数量
W=/home/linaro/ws_full
TOT=$W/.pkgtotal

echo "rc=$(cat "$W/rebuild_ws.rc" 2>/dev/null)"
echo "phase=$(grep -oE '^\[[0-9:]+\] --- .*' "$W/rebuild_ws.log" 2>/dev/null | tail -1 | sed 's/^\[[0-9:]*\] //')"
echo "elapsed=$(ps -o etimes= -p "$(pgrep -f 'rebuild_ws.sh' | head -1)" 2>/dev/null | tr -d ' ')"

now=$(date +%s)
for ws in livox_ws hl_ws; do
    [ -d "$W/$ws/build" ] || continue
    for b in "$W/$ws/build"/*/; do
        pkg=$(basename "$b")
        [ -d "$b/CMakeFiles" ] || continue
        built=$(find "$b" -name '*.o' 2>/dev/null | wc -l)
        total=$(grep -m1 "^$ws/$pkg=" "$TOT" 2>/dev/null | cut -d= -f2)
        echo "pkg=$ws/$pkg:$built:${total:-0}"
    done
done
echo "ts=$now"
