#!/bin/bash
# ============================================================
# 在车机上重编外部工作区（hl_ws / ws_livox），并落位到 ~/hl_ws、~/ws_livox
#
# 编哪个由 WS_TARGETS 决定（默认 all = 两个都编）。调用方 deploy/rebuild_ws.py
# 按源码指纹（deploy/ws_fingerprint.py）自动选：只改 hl_ws 就只编 hl_ws，
# 只改 livox 就连带重编 hl_ws（hl_ws 的 lidar_tilt_correction 链 livox_ros_driver2）。
#
# 为什么要有这个脚本
#   仓库里的 ~/hl_ws、~/ws_livox 副本带着我们的改动（lightning 的定位/PGO/
#   走廊约束、boustrophedon 的建图补丁、grinder_remote 的反馈口径、
#   FAST_LIO 的参数）。厂商自带的构建入口是**增量** colcon，其中
#   boustrophedon_navigation/setup.sh 还带 --symlink-install ——
#   增量会把"改了却没编进去"藏成只能上车才暴露的故障；--symlink-install
#   产出的 install 里全是绝对软链 + .egg-link，只能在原地运行，拷走即悬空
#   （2026-10-25 建图失败就是这条）。
#
# 本脚本的规矩（没有开关可绕）
#   1. 每个本次要编的工作区：rm -rf build/install，全量，不复用任何 .o/.so
#   2. 一律不带 --symlink-install：install 里是实体文件，可独立分发
#   3. 源码只认仓库版（由 deploy/rebuild_ws.py 上传到 $WORK/src_repo）
#   4. 编完先自检（软链/悬空/egg-link 必须为 0）再落位；自检不过不动现场
#   5. 不在本次目标里的工作区：build/ 与车上 install 一律不碰
#
# 调用方: python deploy/rebuild_ws.py     （本地一条命令：打包源码→上传→跑本脚本）
# 日志:   $WORK/rebuild_ws.log   退出码: $WORK/rebuild_ws.rc（0 成功 / 1 失败）
# ============================================================
set -o pipefail

WORK=${WORK:-/home/linaro/ws_full}
HL_WS=${HL_WS:-/home/linaro/hl_ws}
WS_LIVOX=${WS_LIVOX:-/home/linaro/ws_livox}
LOG=$WORK/rebuild_ws.log
RC=$WORK/rebuild_ws.rc
TS=$(date +%Y%m%d-%H%M%S)

# 编哪个工作区由调用方按源码指纹决定（deploy/ws_fingerprint.py）：
#   WS_TARGETS=all            两个都编（默认，全量）
#   WS_TARGETS=livox,hl_ws    两个都编（顺序固定 livox 先）
#   WS_TARGETS=livox          只编 livox，hl_ws 的 install 原样保留
#   WS_TARGETS=hl_ws          只编 hl_ws，livox 用车上现成的 install
# 没要求编的那个工作区：不删 build/、不覆盖 install，等于完全不动。
TARGETS=${WS_TARGETS:-all}
want() {
    [ "$TARGETS" = "all" ] && return 0
    case ",$TARGETS," in *",$1,"*) return 0 ;; esac
    return 1
}

rm -f "$RC"
: > "$LOG"
exec >>"$LOG" 2>&1

say() { echo "[$(date '+%H:%M:%S')] $*"; }
die() { say "失败: $*"; echo 1 >"$RC"; exit 1; }

say "=== 重编开始（$(nproc) 核，$(date '+%F %T')，目标: $TARGETS）==="
# 不能开 set -u：ROS 的 setup.bash 会引用未绑定变量
source /opt/ros/humble/setup.bash

# ── 0. 编译依赖自检 ──
# pcl_ros / Pangolin 是 fast_lio、lightning 的 find_package 依赖。车机上曾出现
# "编过之后被卸掉"（CMakeCache 里还留着路径，目录却没了），这里每次显式校验，
# 缺了就补 —— 否则 configure 阶段才报错，白等十几分钟。
say "--- 0. 编译依赖自检 ---"
_missing=""
[ -f /opt/ros/humble/share/pcl_ros/cmake/pcl_rosConfig.cmake ] || _missing="$_missing ros-humble-pcl-ros"
[ -f /opt/ros/humble/lib/cmake/Pangolin/PangolinConfig.cmake ] || _missing="$_missing ros-humble-pangolin"
if [ -n "$_missing" ]; then
    say "缺少依赖:$_missing → apt 安装"
    # shellcheck disable=SC2086
    sudo -n apt-get install -y $_missing || die "依赖安装失败（需要车机能访问 apt 源）"
fi
say "依赖就绪: pcl_ros $(ls /opt/ros/humble/share/pcl_ros/cmake/pcl_rosConfig.cmake >/dev/null 2>&1 && echo ok)"

# Livox-SDK2 不在 apt 源里：livox_ros_driver2 的 CMakeLists 用 find_library 在
# /usr/local/lib 找 liblivox_lidar_sdk_shared.so / liblivox_lidar_sdk_static.a，
# 缺了 configure 阶段就 REQUIRED 失败。正常由安装包 usr-local/ 铺；没有就当场告诉怎么补，
# 别等到编了十几分钟才报一行 CMake 错误（2026-10-26 卸载重装实测）。
if want livox && [ ! -f /usr/local/lib/liblivox_lidar_sdk_shared.so ]; then
    die "缺 Livox-SDK2（/usr/local/lib/liblivox_lidar_sdk_shared.so）—— 由安装包 usr-local/ 提供；
         或现场编译: cd Ros2/livox/Livox-SDK2 && cmake -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j4 && sudo cmake --install build && sudo ldconfig"
fi

# ── 1. 准备源码（仓库版，全新工作区；只准备要编的那个）──
say "--- 1. 准备源码 ---"
if want livox; then
    [ -d "$WORK/src_repo/livox_ws/src" ] || die "源码未就绪: $WORK/src_repo/livox_ws/src（应由 deploy/rebuild_ws.py 上传）"
    rm -rf "$WORK/livox_ws"
    mkdir -p "$WORK/livox_ws/src"
    cp -a "$WORK/src_repo/livox_ws/src/." "$WORK/livox_ws/src/" || die "拷贝 ws_livox 源码失败"
    say "livox 包: $(ls "$WORK/livox_ws/src" | tr '\n' ' ')"
else
    say "livox 不在本次范围，保留 $WORK/livox_ws 与车上 install 不动"
fi
if want hl_ws; then
    [ -d "$WORK/src_repo/hl_ws" ] || die "源码未就绪: $WORK/src_repo/hl_ws（应由 deploy/rebuild_ws.py 上传）"
    rm -rf "$WORK/hl_ws"
    mkdir -p "$WORK/hl_ws/src"
    cp -a "$WORK/src_repo/hl_ws/." "$WORK/hl_ws/src/" || die "拷贝 hl_ws 源码失败"
    say "hl_ws 包: $(ls "$WORK/hl_ws/src" | tr '\n' ' ')"
else
    say "hl_ws 不在本次范围，保留 $WORK/hl_ws 与车上 install 不动"
fi

export MAKEFLAGS=-j4   # RK3588S 8 核 / 8G 内存，-j4 避免 lightning 的模板实例化把内存打满

# ── 2. ws_livox 全量 ──
if want livox; then
    say "--- 2. ws_livox 全量编译 ---"
    cd "$WORK/livox_ws" || die "进入 ws_livox 失败"
    # ROS_EDITION / DISTRO_ROS 必须传：livox_ros_driver2 的 CMakeLists 只有
    # DISTRO_ROS=humble 时才走 rosidl_generate_interfaces 暴露的 INCLUDE_DIRS，
    # 否则 configure 阶段 LIVOX_INTERFACES_INCLUDE_DIRECTORIES 是 NOTFOUND
    colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release -DROS_EDITION=ROS2 -DDISTRO_ROS=humble \
        || die "ws_livox 编译失败"
else
    say "--- 2. ws_livox 跳过（本次不改）---"
fi

# ── 3. hl_ws 全量（先 source ws_livox，lightning 要 livox_ros_driver2）──
if want hl_ws; then
    say "--- 3. hl_ws 全量编译 ---"
    cd "$WORK/hl_ws" || die "进入 hl_ws 失败"
    # livox 本次没编时，$WORK/livox_ws 里没有新产物，改用车上现成的 install
    if [ -f "$WORK/livox_ws/install/setup.bash" ]; then
        # shellcheck disable=SC1091
        source "$WORK/livox_ws/install/setup.bash"
    else
        # shellcheck disable=SC1091
        source "$WS_LIVOX/install/setup.bash"
    fi
    # hl_ws 降到 -j2：lightning 的 laser_mapping.cc / pgo 这几个 TU 单个就要 2~3G 内存，
    # -j4 在 8G 的 RK3588S 上会被内核 OOM 杀掉 cc1plus —— 报错长这样：
    #   "c++: fatal error: 已杀死 signal terminated program cc1plus"
    #   看着像编译错误，其实是内存不够
    export MAKEFLAGS=-j2
    colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release || die "hl_ws 编译失败"
else
    say "--- 3. hl_ws 跳过（本次不改）---"
fi

# ── 4. 自检：必须是可以脱离源码树独立运行的 install ──
say "--- 4. 产物自检 ---"
_bad=0
_check=""
for pair in "livox:$WORK/livox_ws" "hl_ws:$WORK/hl_ws"; do
    tag=${pair%%:*}; ws=${pair#*:}
    want "$tag" || continue      # 没编的工作区没有新产物，不参与自检
    _check="$_check $ws/install"
    _link=$(find "$ws/install" -type l 2>/dev/null | wc -l)
    _dangling=$(find "$ws/install" -xtype l 2>/dev/null | wc -l)
    _egg=$(find "$ws/install" -name '*.egg-link' 2>/dev/null | wc -l)
    _size=$(du -sh "$ws/install" | cut -f1)
    say "  $(basename "$ws"): 软链 $_link / 悬空 $_dangling / egg-link $_egg / $_size"
    [ "$_dangling" -eq 0 ] || _bad=1
    [ "$_egg" -eq 0 ] || _bad=1
done
# ELF 的 RUNPATH 里若还指着 build/，说明产物离不开编译目录（分发时会悬空）
if [ -n "$_check" ]; then
    # shellcheck disable=SC2086
    _runpath=$(grep -rl "$WORK/build" --include='*.so*' $_check 2>/dev/null | wc -l)
    say "  引用了编译目录的 .so: $_runpath（运行时靠 setup.bash 的 LD_LIBRARY_PATH，可为 0 最好）"
fi
[ "$_bad" -eq 0 ] || die "产物自检不通过（悬空软链或 egg-link 存在），现场未改动"

# 记下本次各包的目标文件数，作为下次跑进度条的分母（rebuild_ws_progress.sh 读它）
: >"$WORK/.pkgtotal.tmp"
for pair in "livox:livox_ws" "hl_ws:hl_ws"; do
    tag=${pair%%:*}; ws=${pair#*:}
    want "$tag" || continue
    for b in "$WORK/$ws/build"/*/; do
        _pkg=$(basename "$b")
        [ -d "$b/CMakeFiles" ] || continue
        echo "$ws/$_pkg=$(find "$b" -name '*.o' | wc -l)" >>"$WORK/.pkgtotal.tmp"
    done
done
mv "$WORK/.pkgtotal.tmp" "$WORK/.pkgtotal"

# ── 5. 落位：备份旧 install，换新的 ──
say "--- 5. 落位 ---"
for pair in "$WS_LIVOX:$WORK/livox_ws:livox" "$HL_WS:$WORK/hl_ws:hl_ws"; do
    dst=${pair%%:*}; rest=${pair#*:}; src=${rest%%:*}; tag=${rest##*:}
    if ! want "$tag"; then
        say "  跳过 $dst/install（本次不改 $tag，原样保留）"
        continue
    fi
    [ -d "$src/install" ] || die "新产物不存在: $src/install"
    # 只保留最近一份备份：每跑一次就攒一个 install.bak.<时间戳>，重跑几轮就悄悄吃掉
    # 几十 MB（2026-10-25 实测 4 个共 25MB）。先清旧的，再挪新的，始终只有一份回滚点。
    if compgen -G "$dst/install.bak.*" >/dev/null 2>&1; then
        say "  清理更早的备份: $(ls -d "$dst"/install.bak.* | tr '\n' ' ')"
        rm -rf "$dst"/install.bak.* || die "清理旧备份失败: $dst/install.bak.*"
    fi
    if [ -e "$dst/install" ]; then
        say "  备份 $dst/install → $dst/install.bak.$TS"
        mv "$dst/install" "$dst/install.bak.$TS" || die "备份 $dst/install 失败"
    fi
    cp -a "$src/install" "$dst/install" || die "落位 $dst/install 失败"
    say "  已落位 $dst/install（$(du -sh "$dst/install" | cut -f1)）"
    say "  回滚命令: rm -rf $dst/install && mv $dst/install.bak.$TS $dst/install"
done

# ── 6. 重启并验证包可见 ──
say "--- 6. 重启服务 ---"
sudo -n systemctl restart robot-controller || die "重启 robot-controller 失败"
for _i in $(seq 1 30); do
    sleep 2
    if systemctl is-active --quiet robot-controller; then break; fi
done
systemctl is-active robot-controller

say "--- 7. 包可见性 ---"
# 两个工作区的 install 都要在（本次没编的那个也还在车上），缺一个就说明现场不完整
for ws in "$HL_WS" "$WS_LIVOX"; do
    [ -f "$ws/install/setup.bash" ] || die "缺少 $ws/install/setup.bash，现场不完整"
    # shellcheck disable=SC1090
    source "$ws/install/setup.bash"
done
for p in lightning boustrophedon_navigation grinder_remote human_tracker_ros2 fast_lio livox_ros_driver2; do
    if ros2 pkg prefix "$p" >/dev/null 2>&1; then say "  ok   $p"; else say "  MISS $p"; _bad=1; fi
done

say "=== 完成（$(date '+%F %T')）==="
[ "$_bad" -eq 0 ] || die "有包不可见"
echo 0 >"$RC"
