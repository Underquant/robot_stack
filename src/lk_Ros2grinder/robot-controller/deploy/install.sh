#!/bin/bash
# ============================================================
# robot-controller 安装脚本
# 将项目部署到 /opt/robot-controller 并注册系统服务
# 用法: sudo bash deploy/install.sh [--map-dir=/path/to/maps] [--data-dir=/path/to/data] [--log-dir=/path/to/logs]
# ============================================================

set -euo pipefail

RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
CYAN='\033[0;36m'
NC='\033[0m'

INSTALL_DIR="/opt/robot-controller"
ENV_DIR="/etc/robot-controller"
SERVICE_NAME="robot-controller.service"

# ── 日志函数：必须在参数解析之前定义 ──
# 未知参数分支要调 log_error，原先定义在其后 → `set -e` 下报 command not found 并以 127 退出，
# 真正的中文提示永远打不出来。
log_info()    { echo -e "[${CYAN}INFO${NC}]    $1"; }
log_success() { echo -e "[${GREEN}SUCCESS${NC}] $1"; }
log_warning() { echo -e "[${YELLOW}WARNING${NC}] $1"; }
log_error()   { echo -e "[${RED}ERROR${NC}]   $1"; }

log_step() {
    echo ""
    echo -e "${CYAN}━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━${NC}"
    echo -e "${CYAN}● $1${NC}"
    echo -e "${CYAN}━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━${NC}"
}

MAP_DIR=""
DATA_DIR=""
LOG_DIR=""

for arg in "$@"; do
    case $arg in
        --map-dir=*)
            MAP_DIR="${arg#*=}"
            ;;
        --data-dir=*)
            DATA_DIR="${arg#*=}"
            ;;
        --log-dir=*)
            LOG_DIR="${arg#*=}"
            ;;
        *)
            log_error "未知参数: $arg"
            exit 1
            ;;
    esac
done

# ── 检查 root ──
if [ "$EUID" -ne 0 ]; then
    log_error "请以 root 身份运行: sudo bash deploy/install.sh"
    exit 1
fi

echo ""
echo "╔══════════════════════════════════════════════════════╗"
echo "║      robot-controller 系统服务安装脚本               ║"
echo "╚══════════════════════════════════════════════════════╝"
echo ""

# ── 1. 获取源码目录（脚本所在项目的根目录） ──
SCRIPT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
log_info "源码目录: $SCRIPT_DIR"

# ── 2. 创建目标目录 ──
log_step "创建目录结构"
mkdir -p "$INSTALL_DIR"
mkdir -p "$INSTALL_DIR/data"
mkdir -p "$INSTALL_DIR/logs"
mkdir -p "$INSTALL_DIR/maps"
mkdir -p "$INSTALL_DIR/app"
mkdir -p "$ENV_DIR"
log_success "目录已创建"

# ── 3. 复制代码 ──
log_step "复制代码文件"

# Python 模块
cp -r "$SCRIPT_DIR/app" "$INSTALL_DIR/"
cp -r "$SCRIPT_DIR/business" "$INSTALL_DIR/"
cp -r "$SCRIPT_DIR/sbRosMqtt" "$INSTALL_DIR/"
cp "$SCRIPT_DIR/main.py" "$INSTALL_DIR/"
cp "$SCRIPT_DIR/requirements.txt" "$INSTALL_DIR/"
# setup.py 是 Cython 保护的编译入口: deploy/cython_build.py 找不到它就直接 exit(1),
# 少拷这一个文件 = 编译必失败 = 安装中止
cp "$SCRIPT_DIR/setup.py" "$INSTALL_DIR/"

# 脚本 & 版本文件
cp "$SCRIPT_DIR/start.sh" "$INSTALL_DIR/"
cp "$SCRIPT_DIR/stop.sh" "$INSTALL_DIR/"
cp "$SCRIPT_DIR/VERSION" "$INSTALL_DIR/"

# deploy 目录（update.sh、cython_build.py、签名公钥、平台通道刷写钩子）
mkdir -p "$INSTALL_DIR/deploy/signing"
mkdir -p "$INSTALL_DIR/deploy/ota"
cp "$SCRIPT_DIR/deploy/update.sh" "$INSTALL_DIR/deploy/"
cp "$SCRIPT_DIR/deploy/cython_build.py" "$INSTALL_DIR/deploy/"
# 配置键补齐器：install.sh / update.sh 用它把包内新增的配置键补进现场持久化配置
# （config.yaml / lightning.yaml / /etc/robot-controller/env / systemd unit）。
# 缺它 = 所有补键调用静默跳过，新版本新增的参数永远进不了升级现场。
if [ -f "$SCRIPT_DIR/deploy/ensure_config_keys.py" ]; then
    cp "$SCRIPT_DIR/deploy/ensure_config_keys.py" "$INSTALL_DIR/deploy/"
fi
# 雷达 IP 校准工具（net_lidar.sh 在「固定地址 ping 不通」时调用，把被现场改过的雷达
# 地址写回 config.yaml 的 lidar_ip）
if [ -f "$SCRIPT_DIR/deploy/tools/livox_set_ip.py" ]; then
    mkdir -p "$INSTALL_DIR/deploy/tools"
    cp "$SCRIPT_DIR/deploy/tools/livox_set_ip.py" "$INSTALL_DIR/deploy/tools/"
fi
# MQTT action=debug 的受控诊断脚本与白名单清单（只执行清单里登记的脚本）
mkdir -p "$INSTALL_DIR/deploy/debug_scripts"
cp "$SCRIPT_DIR/deploy/debug_scripts/manifest.json" "$INSTALL_DIR/deploy/debug_scripts/"
cp "$SCRIPT_DIR/deploy/debug_scripts/"*.sh "$INSTALL_DIR/deploy/debug_scripts/" 2>/dev/null || true
# 离线一键安装链路（离线依赖 wheel / 依赖安装脚本 / 前置体检 / 额外依赖清单）
# 统一落 deploy/installer/，与 deploy/ 下的 OTA 部署脚本分开。
mkdir -p "$INSTALL_DIR/deploy/installer"
# 依赖安装脚本（离线优先）—— install.sh / update.sh 都调它，缺了则回退公网 pip
if [ -f "$SCRIPT_DIR/deploy/installer/install_deps.sh" ]; then
    cp "$SCRIPT_DIR/deploy/installer/install_deps.sh" "$INSTALL_DIR/deploy/installer/"
fi
# 系统库补全（apt，联网）：PCL / OpenCV / glog 等 —— 工作区成品链的系统库，清单见
# docs/第三方依赖清单.md §4.2。install.sh / update.sh 都调它。
if [ -f "$SCRIPT_DIR/deploy/installer/install_sysdeps.sh" ]; then
    cp "$SCRIPT_DIR/deploy/installer/install_sysdeps.sh" "$INSTALL_DIR/deploy/installer/"
fi
# 车机额外依赖清单（numpy / Cython / setuptools）：与 install_deps.sh 同目录，车机上只缺才装
if [ -f "$SCRIPT_DIR/deploy/installer/requirements-device.txt" ]; then
    cp "$SCRIPT_DIR/deploy/installer/requirements-device.txt" "$INSTALL_DIR/deploy/installer/"
fi
# 离线依赖 wheel（--offline 打的包才有）；存在则由 install_deps.sh 离线安装
if [ -d "$SCRIPT_DIR/deploy/installer/wheels" ]; then
    mkdir -p "$INSTALL_DIR/deploy/installer/wheels"
    cp "$SCRIPT_DIR/deploy/installer/wheels"/*.whl "$INSTALL_DIR/deploy/installer/wheels/" 2>/dev/null || true
fi
# 车机 WiFi 热点(AP)+互联网共享配置脚本，含 wlan1 现场 WiFi 上行（默认连 禾伦_5G，
# 见脚本内 STA_SSID/STA_PSK）。装机末尾 §9 会自动跑一次；也可手动执行:
#   sudo bash $INSTALL_DIR/deploy/net_ap.sh
cp "$SCRIPT_DIR/deploy/net_ap.sh" "$INSTALL_DIR/deploy/"
# 车机「雷达网口」静态地址配置脚本（装完即由 §9b 自动跑一次，把雷达网口配成
# 192.168.3.50/24 等静态地址；也可手动执行）:
#   sudo bash $INSTALL_DIR/deploy/net_lidar.sh
cp "$SCRIPT_DIR/deploy/net_lidar.sh" "$INSTALL_DIR/deploy/"
# 车机 headless 化脚本（卸图形桌面 + 切 multi-user.target）。装机末尾 §10 自动执行（-y）；
# 也可手动执行:
#   sudo bash $INSTALL_DIR/deploy/headless.sh [-y]
cp "$SCRIPT_DIR/deploy/headless.sh" "$INSTALL_DIR/deploy/"
# 平台 MQTT 主动升级的刷写钩子（协议 09 § cmd = apply）：p09 按
# sbRos.config.FIRMWARE_APPLY_SCRIPT 找它，缺了平台通道 apply 必失败
cp "$SCRIPT_DIR/deploy/ota/apply.sh" "$INSTALL_DIR/deploy/ota/"
if [ -f "$SCRIPT_DIR/deploy/signing/public.pem" ]; then
    cp "$SCRIPT_DIR/deploy/signing/public.pem" "$INSTALL_DIR/deploy/signing/"
fi
chmod +x "$INSTALL_DIR/start.sh" "$INSTALL_DIR/stop.sh" "$INSTALL_DIR/deploy/update.sh" "$INSTALL_DIR/deploy/net_ap.sh" "$INSTALL_DIR/deploy/net_lidar.sh" "$INSTALL_DIR/deploy/headless.sh"
chmod +x "$INSTALL_DIR/deploy/debug_scripts/"*.sh 2>/dev/null || true

log_success "代码复制完成"

# ── 4. Cython 编译（保护核心 Python 代码）──
# 编译前先备好 ccache + swap：本脚本在车机上要真编译（主包 .so 的 Cython 编译，以及后续
# ROS 工作区的 colcon build）。ccache 让源码没变的编译单元直接命中（缓存在 $HOME/.cache/ccache
# 跨安装累计）；swap 兜住 7.7G 内存的车编大模板 TU 时被内核 OOM 杀掉（报「已杀死 signal
# terminated program cc1plus」，看着像编译错误其实是内存不够）。幂等、失败只告警，绝不阻断安装。
if [ -f "$SCRIPT_DIR/deploy/ensure_build_cache.sh" ]; then
    log_step "编译加速就绪（ccache + swap）"
    bash "$SCRIPT_DIR/deploy/ensure_build_cache.sh" 2>&1 | sed 's/^/    /' || true
fi

# 编译失败 = 明文 .py 留在 $INSTALL_DIR，等于源码上线。所以这里硬失败中止，不给
# "以源码形式运行"这条路。修好 Cython/gcc 后重跑本脚本，成功那一次会把 .py 删干净。
# 服务注册/启动在本步之后，中止即代表什么都没装成、什么都没起。
log_step "Cython 编译"
if [ ! -f "$SCRIPT_DIR/deploy/cython_build.py" ]; then
    log_error "未找到 cython_build.py，无法编译，安装中止（禁止源码上线）"
    exit 1
fi
# 先清掉外来的 MANIFEST.json。本脚本走**源码**安装，而 /opt 下的 MANIFEST.json 只有
# 可能来自上一轮**二进制 OTA 包**（update.sh 装进去的，install.sh 自己从不写它）。
# cython_build 的「按包内 MANIFEST 逐条核对 .so」是给二进制包兜完整性用的，会把这个
# 外来清单当成本次安装的期望清单 —— 源码安装的文件集与它无对应关系，于是出现
# 「包内 MANIFEST.json 声明但磁盘缺失的 .so」这类**与本次安装无关**的中止/误报。
# 源码安装的完整性由 .py 现算覆盖（见 cython_build 的受保护清单），不依赖 MANIFEST。
rm -f "$INSTALL_DIR/MANIFEST.json"
if ! python3 "$SCRIPT_DIR/deploy/cython_build.py" "$INSTALL_DIR"; then
    log_error "Cython 编译失败，安装中止（禁止源码上线）"
    # 中止也不能留明文：把第 3 步刚拷进去的业务 .py 删掉。但**判据必须与
    # cython_build.remove_source_files 一致：只有该模块已存在对应 .so 时才删**。
    # 为什么不能"见 .py 就删"（旧写法）—— 本轮中止前 cython_build 已经把判定为
    # "需重编"的模块的旧 .so 删掉了（cython_build.py 第 573-575 行），此时那个 .py
    # 是该模块**唯一**的存在形式；删掉就两边都没有，模块凭空消失。旧写法还只保护各
    # 根目录**顶层**的 __init__.py，保护不到嵌套包的 __init__ ——
    # sbRos/config/__init__.py 正是这一类（里面有 DEVICE_ID / DATA_DIR），
    # 被删后 sbRos/config/ 成了空目录，服务重启 import 直接失败（实测 90 号车踩到）。
    log_error "清理已拷入的明文源码..."
    _kept=0
    for _src in app business sbRosMqtt; do
        [ -d "$INSTALL_DIR/$_src" ] || continue
        while IFS= read -r _py; do
            _mod="${_py%.py}"
            if [ -n "$(find "$(dirname "$_py")" -maxdepth 1 \
                        -name "$(basename "$_mod").cpython-*.so" -print -quit 2>/dev/null)" ]; then
                rm -f "$_py"
            else
                _kept=$((_kept + 1))
            fi
        done < <(find "$INSTALL_DIR/$_src" -type f -name '*.py')
    done
    if [ "$_kept" -gt 0 ]; then
        log_warning "有 $_kept 个 .py 没有对应 .so，已保留（删掉会让该模块彻底消失）"
    fi
    log_error "明文源码已清理；本次未注册、未启动服务，请修复后重跑本脚本"
    exit 1
fi

# ── 4.5 系统库补全（apt，联网）──
# 工作区成品（hl_ws / ws_livox）链着 PCL 1.12 / OpenCV 4.5d / glog / gflags / TBB / yaml-cpp
# 等**系统库**，不归我们分发；缺了会在后面的 colcon build 或节点启动阶段才报
# 「error while loading shared libraries」。脚本幂等，且末尾会用 ldd 复核成品。
log_step "补齐系统库（PCL / OpenCV / glog 等）"
if [ -f "$SCRIPT_DIR/deploy/installer/install_sysdeps.sh" ]; then
    if ! bash "$SCRIPT_DIR/deploy/installer/install_sysdeps.sh"; then
        log_error "系统库缺失且无法补齐 —— 继续安装会导致服务起不来"
        log_error "  请确认本机能上外网（apt 源可达），或由镜像预置这些库后重跑"
        exit 1
    fi
else
    log_warning "未找到 install_sysdeps.sh，跳过系统库补全（需由镜像预置 PCL / OpenCV 等）"
fi
log_success "系统库补全完成"

# ── 5. 安装 Python 依赖（离线优先）──
log_step "安装 Python 依赖"
if [ -f "$SCRIPT_DIR/deploy/installer/install_deps.sh" ]; then
    bash "$SCRIPT_DIR/deploy/installer/install_deps.sh" "$INSTALL_DIR"
else
    log_warning "未找到 install_deps.sh，回退公网安装"
    pip install -r "$INSTALL_DIR/requirements.txt" -q
fi
log_success "依赖安装完成"

# ── 6. 配置文件 ──
log_step "配置文件"
mkdir -p "$INSTALL_DIR/config"
if [ ! -f "$INSTALL_DIR/config/config.yaml" ]; then
    if [ -f "$SCRIPT_DIR/config/config.yaml" ]; then
        cp "$SCRIPT_DIR/config/config.yaml" "$INSTALL_DIR/config/config.yaml"
    else
        cat > "$INSTALL_DIR/config/config.yaml" << EOF
# 机器人配置文件 - 用户可手动编辑此文件

# ── 设备配置 ──
device_id: "car_001"
robot_name: "研磨机器人"
robot_type: "robot_grinder_3h"
robot_model: "SB-AGV-001"
# 雷达型号（按台装配决定，与机型无关；可选值见 config/models/lidars.yaml）
# 本车队实装 MID360s；换型号在此改，launch/config 文件名跟着变
lidar_type: "mid360s"
# 雷达 IP（每台各自，与型号无关）。留空 = 参数页「雷达 IP 地址」由现场填；
# 不预置占位值 —— 曾因硬编码网段与现场不符而误导排障。
lidar_ip: ""

# ── 服务器配置 ──
server_port: 8000
server_host: "0.0.0.0"

# ── 应用配置 ──
app_upgrade_api_url: ""
# 平台 HTTP 域名（协议 10 册）：签到 / 日志上报 / OTA 四端点共用这一个域名，必须 https、不带路径
platform_http_host: "https://z2.subei88.com"
# 出厂密钥（协议 10 § 签到换令牌，**备用**）：当前签到免密钥，留空即可；平台要加固签名时才填
platform_device_secret: ""

# ── 模拟模式开关 ──
# true = 无真实设备，使用模拟数据；false = 真实ROS2设备连接
# 本键缺省时 sbRos/config 取 True ⇒ 现场车必须显式 false，否则指令不发真 ROS 话题
simulation_mode: false
EOF
    fi
    log_info "已创建 $INSTALL_DIR/config/config.yaml，请根据实际环境修改:"
    log_info "  - device_id（设备唯一标识）"
    log_info "  - robot_name（机器人名称）"
    log_info "  - server_port（Web服务器端口）"
    log_info "  - lidar_type / lidar_ip（雷达型号与雷达 IP，型号可选值见 config/models/lidars.yaml）"
    log_info "  - data_dir/map_dir（数据/地图目录）"
    log_info "  - platform_device_secret（出厂密钥，**备用**键：当前签到免密钥，可不填）"
else
    log_info "配置文件已存在: $INSTALL_DIR/config/config.yaml（跳过）"
fi

# ── 6.0 机型名迁移：老版本默认值 robot_grinder_a 已无对应机型 profile ──
# 与 deploy/update.sh 同一段逻辑（两处都是升级入口，行为必须一致）。
# 老默认值会让 import sbRos.config 抛 FileNotFoundError（机型文件不存在）＝ 服务起不来，
# 故在这里改写；只认这一个已知旧值、不做模糊匹配，其它名字仍旧 fail-fast 暴露。
# 幂等：迁移后再跑不匹配，不产生二次改写。
_CFG_YAML="$INSTALL_DIR/config/config.yaml"
if [ -f "$_CFG_YAML" ] && grep -qE "^[[:space:]]*robot_type[[:space:]]*:[[:space:]]*[\"']?robot_grinder_a[\"']?[[:space:]]*(#.*)?$" "$_CFG_YAML"; then
    sed -i -E "s/^([[:space:]]*robot_type[[:space:]]*:[[:space:]]*)[\"']?robot_grinder_a[\"']?/\1\"robot_grinder_3h\"/" "$_CFG_YAML"
    log_warning "机型名迁移: robot_type robot_grinder_a → robot_grinder_3h（老默认值已无对应 profile）"
    log_warning "  本台实为单头/双头机型时，请把该行改成 robot_grinder_1h / robot_grinder_2h 再重启服务"
fi

# ── 6.0a 老机型名识别：Grinder / AGV 已无对应机型 profile ──
# 与 deploy/update.sh 同一段逻辑（两处都是升级入口，行为必须一致）。
# 这两个名字是机型改造前的叫法（现网实测 192.168.1.112 上就是 Grinder），改造后
# config/models/ 只有 robot_grinder_1h / 2h / 3h 三份 —— 留着它 import sbRos.config
# 就抛 FileNotFoundError ＝ 后端起不来（不是某个功能不工作）。
# **只提醒、不代填**：Grinder / AGV 推不出头数，替它猜一个等于「按错机型跑」
# （头数决定磨盘转速字段个数、点云主题），比停在旧值上更贵 —— 头数必须现场核对。
# 与上面 6.0 的区别：robot_grinder_a 的目标机型是确定的（3h），这里不是，故不改写。
if [ -f "$_CFG_YAML" ] && grep -qE "^[[:space:]]*robot_type[[:space:]]*:[[:space:]]*[\"']?(Grinder|AGV)[\"']?[[:space:]]*(#.*)?$" "$_CFG_YAML"; then
    _old_model=$(sed -nE "s/^[[:space:]]*robot_type[[:space:]]*:[[:space:]]*[\"']?([^\"'[:space:]#]+).*/\1/p" "$_CFG_YAML" | head -1)
    log_error "机型名过旧: robot_type = $_old_model 已无对应机型 profile → 服务起不来"
    log_error "  请改成 robot_grinder_1h（单头）/ robot_grinder_2h（双头）/ robot_grinder_3h（三头）之一后重启服务"
    log_error "  头数须现场核对，本脚本不代为填写（猜错＝按错机型跑）"
fi

# ── 6.0b 雷达型号提示：lidar_type 未指定时驱动按默认 mid360s 起 ──
# 与 deploy/update.sh 同一段逻辑（两处都是升级入口，行为必须一致）。
# 只提醒、不代填：型号是装配时才确定的事实，替它写个值会把「没配」伪装成「配好了」。
# 「未指定」= 键不存在 / 冒号后为空 / 只写了空引号 / 只写了注释，四种都算。
if [ -f "$_CFG_YAML" ] && ! grep -qE "^[[:space:]]*lidar_type[[:space:]]*:[[:space:]]*[\"']?[^[:space:]#\"']" "$_CFG_YAML"; then
    log_warning "config.yaml 未指定 lidar_type → 雷达驱动将按默认 mid360s 启动"
    log_warning "  本台若不是 MID360s，请加一行 lidar_type: \"<型号>\" 再重启服务（可选值见 config/models/lidars.yaml）"
fi

# ── 6.0c 手动指令看门狗补键：manual_cmd_timeout_ms 缺失时按 3000 补上 ──
# 与 deploy/update.sh 同一段逻辑（两处都是升级入口，行为必须一致）。
# 与上面 lidar_type 的「只提醒、不代填」**语义不同、故处理不同**：lidar_type 是装配时才
# 确定的事实（推不出来，代填＝按错型号跑），而本键是**全车队统一的设备侧常量** ——
# 它由 App 摇杆的保活间隔（RobotJoystickView.HEARTBEAT_MS = 2000ms）决定，与机型 /
# 装配 / 现场都无关，所以这里直接补写。
# 缺键的后果不是报错而是静默退化：代码兜底值若小于 2s 保活，按住摇杆也会被周期性强制
# 归零，形成「转 1s / 停 1s」的 50% 占空比硬停，现场表现就是手动控制一顿一顿
# （2026-09-29 在 192.168.90.1 实测确认：老 config.yaml 缺此键 + 1000ms 兜底，
#  每次 move 后约 1.0s 触发「手动指令超时，自动停止」）。
# 幂等：已有该键则不动（注释掉的行不算已有），不覆盖现场调过的值。
if [ -f "$_CFG_YAML" ] && ! grep -qE "^[[:space:]]*manual_cmd_timeout_ms[[:space:]]*:" "$_CFG_YAML"; then
    cat >> "$_CFG_YAML" << 'EOF'

# ── 手动指令看门狗（协议 03 § move；超时值属设备侧配置，平台不感知）──
# 必须大于 App 摇杆的保活间隔，否则"按住不放"也会周期性被强制归零：
# App 侧 RobotJoystickView.HEARTBEAT_MS = 2000ms（按住时每 2s 重发同一速度），
# 取 1000 会形成"转 1s / 停 1s"的 50% 占空比硬停。3000 = 2s 保活 + 1s 余量。
manual_cmd_timeout_ms: 3000
EOF
    log_warning "config.yaml 缺 manual_cmd_timeout_ms，已补写 3000（缺该键会退化成手动控制一顿一顿）"
fi

# ── 6.0d 数据 / 地图 / 日志落点补键：dir_data / dir_map / dir_log 缺失时按车队基准补上 ──
# 与 deploy/update.sh 同一段逻辑（两处都是安装/升级入口，行为必须一致）。
# 为什么必须补：三键缺失时 sbRos/config 的 get_config_path 与 start.sh 都回落到
# $PROJECT_ROOT/{data,maps,logs}（= /opt/robot-controller/*），而 deploy/config.py 的
# maps_dir/data_dir/logs_dir 与 deploy/sync_maps.py 等工具全按 /home/linaro/sb/v2.0/* 写死 ——
# 两处不一致时工具侧看到的是空目录，地图同步 / 备份全线失效
# （2026-09-30 在 192.168.90.1 实测：数据确实落在 /opt/robot-controller/ 下，
#  而 /home/linaro/sb/v2.0/ 整个不存在）。
# 为什么可代填（与 lidar_type 的「只提醒」语义不同）：落点是全车队统一的设备侧常量，
# 与机型 / 装配 / 现场无关 —— deploy/config.py 对三台车都写同一组值。
# 三键总是同增同减（包内模板里就是一组），故按 dir_data 一个键判存在性即可。
# 幂等：已有该键则整段跳过，不覆盖现场调过的值。
_DATA_BASE="/home/linaro/sb/v2.0"
# --data-dir/--map-dir/--log-dir 优先。本脚本用法行就写着这三个开关，但此前只做
# mkdir + chmod（见 §8 尾部的「外部数据/日志/地图目录」段），**从不写进 config.yaml** ——
# 现场按提示指定了落点，结果 dir_data/dir_map/dir_log 还是默认值，程序仍写在 $_DATA_BASE
# 下（"指定的目录是空的"这类现场困惑即由此而来）。现在命令行给了就以它为准，没给才用默认。
_DATA_K="${DATA_DIR:-$_DATA_BASE/data}"
_MAP_K="${MAP_DIR:-$_DATA_BASE/maps}"
_LOG_K="${LOG_DIR:-$_DATA_BASE/logs}"
if [ -f "$_CFG_YAML" ] && ! grep -qE "^[[:space:]]*dir_data[[:space:]]*:" "$_CFG_YAML"; then
    cat >> "$_CFG_YAML" << EOF

# ── 数据 / 地图 / 日志落点（缺键会退化成 \$PROJECT_ROOT/*，与部署工具不一致）──
dir_data: $_DATA_K
dir_map: $_MAP_K
dir_log: $_LOG_K
EOF
    log_warning "config.yaml 缺 dir_data/dir_map/dir_log，已补写 $_DATA_K / $_MAP_K / $_LOG_K"
    # 存量兼容：老车的数据在 $INSTALL_DIR/{data,maps,logs}，补键后落点变了 ——
    # 在新落点建软链指回旧目录：零拷贝、进程与部署工具立即可用，撤销只需 rm 软链。
    # 不迁移数据：旧目录原样保留。
    for _sub in data maps logs; do
        case $_sub in
            data) _new="$_DATA_K" ;;
            maps) _new="$_MAP_K" ;;
            logs) _new="$_LOG_K" ;;
        esac
        _old="$INSTALL_DIR/$_sub"
        mkdir -p "$(dirname "$_new")" 2>/dev/null || true
        if [ -e "$_new" ] || [ -L "$_new" ]; then
            log_info "已存在 $_new（跳过软链）"
        elif [ -d "$_old" ]; then
            ln -s "$_old" "$_new" 2>/dev/null \
                && log_success "存量兼容: $_new -> $_old（软链，未迁移数据）" \
                || log_warning "软链失败: $_new -> $_old（下次启动会在新落点重建空目录）"
        fi
    done
fi

# ── 6.0e 设备编号缓存迁移：补 dir_data 后落点变了，老缓存必须跟着搬 ──
# 不搬的后果：新落点读不到 .device_no ⟹ generate_device_no() 按硬件指纹重算，而
# uuid.getnode() 取哪张网卡不由人定（781 实测：eth0 -> 908609204190781、
# eth1 -> 905263554774711）⟹ 升级瞬间设备编号变号，MQTT 前缀 /sys/<no>/*、
# 热点 SSID hl_<no>、平台档案全跟着换。
# 旧落点两个都要找（取决于当时是源码装还是二进制装 —— 后者 __file__ 浅一层）：
#   $INSTALL_DIR/data/.device_no                源码布局兜底
#   $(dirname $INSTALL_DIR)/data/.device_no     二进制布局兜底（781 实测 = /opt/data）
# 幂等：新落点已有非空编号则整段跳过。
if [ -f "$_CFG_YAML" ]; then
    _dev_dir=$(awk -F': *' '/^[[:space:]]*dir_data[[:space:]]*:/{print $2; exit}' "$_CFG_YAML" \
        | tr -d '"\r' | sed 's/[[:space:]]*#.*$//; s/[[:space:]]*$//')
    [ -n "$_dev_dir" ] || _dev_dir="$_DATA_BASE/data"
    if [ ! -s "$_dev_dir/.device_no" ]; then
        for _old in "$INSTALL_DIR/data" "$(dirname "$INSTALL_DIR")/data"; do
            [ -s "$_old/.device_no" ] || continue
            mkdir -p "$_dev_dir"
            if cp -n "$_old/.device_no" "$_dev_dir/.device_no" 2>/dev/null; then
                log_success "设备编号缓存已迁移: $_old/.device_no -> $_dev_dir/.device_no"
            else
                log_warning "设备编号缓存迁移失败: $_old -> $_dev_dir（启动后可能重算编号）"
            fi
            break
        done
    fi
fi

# ── 6.0f 平台 HTTP 域名补键：platform_http_host 缺失时按车队共有域名补上 ──
# 与 deploy/update.sh 同一段逻辑（两处都是安装/升级入口，行为必须一致）。
# 为什么必须补：该键是签到 / 日志上报 / OTA 三类 HTTP 能力的**唯一总开关**，
# 留空即全部关闭（app/services/log_upload.py::_http_ready 直接返回 False，日志只入库不上报）。
# 而老 config.yaml 里根本没有这个键 —— 它是后加的，install.sh 又只在**首次安装**时生成
# config.yaml、update.sh 原样保留车机的 config.yaml ⟹ 升级永远补不上。表现为「操作日志 /
# 错误日志一条都上不去、也不签到」，但服务一切正常、脚本侧看不出任何异常
# （2026-09-30 在 192.168.90.1 实测：sys_log 3277 条 / sys_log_err 10573 条全部积压，
#  启动日志每次打「[log_upload] 未配置 platform_http_host，签到与日志上报均不跑」）。
# 为什么可代填（与 lidar_type 的「只提醒、不代填」语义不同）：这是全车队共用的云平台域名，
# 与机型 / 装配 / 现场无关 —— 设备侧不拼路径，域下四个端点路径全由协议 10 册固定。
# 幂等：已有该键则整段跳过，不覆盖现场改过的域名（换域名只需改这一处）。
if [ -f "$_CFG_YAML" ] && ! grep -qE "^[[:space:]]*platform_http_host[[:space:]]*:" "$_CFG_YAML"; then
    cat >> "$_CFG_YAML" << 'EOF'

# ── 平台 HTTP 域名（协议 10 册）：签到 / 日志上报 / OTA 四端点共用这一个域名，必须 https、不带路径 ──
platform_http_host: "https://z2.subei88.com"
# 出厂密钥（协议 10 § 签到换令牌，**备用**）：当前签到免密钥，留空即可；平台要加固签名时才填
platform_device_secret: ""
EOF
    log_warning "config.yaml 缺 platform_http_host，已补写 https://z2.subei88.com（缺该键时签到/日志上报/OTA 全不跑）"
fi

# ── 6.0g Lightning 定位配置补件：lightning.yaml 落**程序面**现场配置目录 ──
# 与 deploy/update.sh 的 _ensure_lightning_yaml 同一段逻辑（两处都是安装/升级入口，
# 行为必须一致；解析链两端也要一致，见 robot_actions/paths.py::lightning_yaml()）。
# 背景：定位与建图共用的 default_livox.yaml 原躺在**源码树**
#   ~/hl_ws/src/lightning-lm-master/config/ 下 —— 是全工程唯一一处「运行期可变状态放在源码树」
#   的配置。它被 4 处消费（start.sh 4e-6 开机常驻定位就地改点云主题 / loc_server 切图就地改
#   map_path / 建图 run_slam_online 共用 / app lidar_apply 派生主题），而成品镜像车只有 install
#   成品、没有 src ⟹ 四处一起打不开 ⟹ 定位进程 `YAML::BadFile` abort（2026-10-14 在
#   192.168.90.1 实测）。真源改到与 config.yaml **同目录**的 $INSTALL_DIR/config/lightning.yaml：
#   · 该目录在 OTA 里整目录回收保留（update.sh §426-452）→ 现场改的 map_path / 主题不丢；
#   · 不参与清车 / 清地图，不会被当数据误删；
#   · 4 处解析到同一份 ⟹ map_path 不分裂。
# 源候选顺序（与 update.sh 一致）：**旧 src 现场文件优先**（含现场 map_path / 主题，
# 做一次性迁移）→ install 树成品（与本机 lightning 二进制同源）→ 包内出厂默认。
# 只补缺、不覆盖：已存在就整段跳过，现场值不被冲。
# 权限不在这里做：chown/chmod 统一放到 §8 **之后** —— 上面的 chmod -R 755 会把它重置。
if [ ! -e "$INSTALL_DIR/config/lightning.yaml" ]; then
    _ly_ws=""
    for _d in /home/linaro/hl_ws /home/ubuntu/hl_ws "${HOME:-/root}/hl_ws"; do
        if [ -d "$_d" ]; then _ly_ws="$_d"; break; fi
    done
    _ly_src=""
    for _c in \
        "${_ly_ws:+$_ly_ws/src/lightning-lm-master/config/default_livox.yaml}" \
        "${_ly_ws:+$_ly_ws/install/lightning/lib/lightning/config/default_livox.yaml}" \
        "${_ly_ws:+$_ly_ws/install/lightning/share/lightning/config/default_livox.yaml}" \
        "$SCRIPT_DIR/deploy/lightning/default_livox.yaml"; do
        if [ -n "$_c" ] && [ -f "$_c" ]; then _ly_src="$_c"; break; fi
    done
    if [ -n "$_ly_src" ]; then
        mkdir -p "$INSTALL_DIR/config"
        if cp "$_ly_src" "$INSTALL_DIR/config/lightning.yaml" 2>/dev/null; then
            log_success "已安装 lightning 定位配置: $INSTALL_DIR/config/lightning.yaml ← $_ly_src"
        else
            log_warning "lightning 定位配置复制失败（源 $_ly_src）"
        fi
    else
        log_warning "未找到 default_livox.yaml 源（本机 hl_ws 与包内 deploy/lightning 都缺），未补件"
        log_warning "  缺它时定位 / 建图进程会因 YAML::BadFile 起不来"
    fi
else
    log_info "lightning 定位配置已存在: $INSTALL_DIR/config/lightning.yaml（跳过）"
fi

# ── 6.0h lightning 配置路径键补键：lightning_yaml 缺失时补默认落点 ──
# 与 deploy/update.sh 同一段逻辑（两处都是安装/升级入口，行为必须一致）。
# 为什么可代填：落点是全车队统一的设备侧常量，与机型 / 装配 / 现场无关。
# 缺键不崩：解析链（paths.lightning_yaml / get_config_path / start.sh _cfg）都会落到
# 同一默认 $INSTALL_DIR/config/lightning.yaml；补键只是把它显式声明出来，给现场一个旋钮。
# 幂等：已有该键则跳过，不覆盖现场改过的路径。
if [ -f "$_CFG_YAML" ] && ! grep -qE "^[[:space:]]*lightning_yaml[[:space:]]*:" "$_CFG_YAML"; then
    cat >> "$_CFG_YAML" << 'EOF'

# ── Lightning 定位/建图共用配置（现场可改 map_path / 点云主题；缺省 = 下面这个绝对路径）──
lightning_yaml: "/opt/robot-controller/config/lightning.yaml"
EOF
    log_warning "config.yaml 缺 lightning_yaml，已补写 /opt/robot-controller/config/lightning.yaml"
fi

# ── 6.1 机型 profile + 雷达型号表（config/models/）──
# 必须装：sbRos/config/__init__.py 在**导入期**就 resolve_model(ROBOT_TYPE) /
# resolve_lidar(lidar_type)，车机上缺这张表 = import sbRos.config 直接抛
# FileNotFoundError = 整个后端起不来（不是雷达单独不工作）。
# 整目录随包覆盖：型号表是出厂固定内容、现场不改（不进 configWrite 白名单），
# 与同目录下「每台各自」的 config.yaml 是两回事，后者必须保留。
log_step "机型 profile / 雷达型号表"
if [ ! -d "$SCRIPT_DIR/config/models" ]; then
    log_error "源码目录缺少 config/models/（机型 profile + 雷达型号表），装上服务也起不来，安装中止"
    exit 1
fi
rm -rf "$INSTALL_DIR/config/models"
cp -a "$SCRIPT_DIR/config/models" "$INSTALL_DIR/config/models"
log_success "型号表已安装: $INSTALL_DIR/config/models/"
log_info "  含: $(ls "$INSTALL_DIR/config/models" | tr '\n' ' ')"

# ── 6.5 环境变量文件（ROS相关）──
if [ ! -f "$ENV_DIR/env" ]; then
    cp "$SCRIPT_DIR/deploy/env.template" "$ENV_DIR/env"
    log_info "已创建 $ENV_DIR/env（ROS环境配置）"
else
    log_info "环境文件已存在: $ENV_DIR/env（跳过）"
fi

# ── 6.5a 清理 env 里的模板示例占位符：ROBOT_UPGRADE_API_URL ──
# 与 deploy/update.sh 同一段逻辑（两处都是安装/升级入口，行为必须一致）。
# 为什么必须清：env.template 老版本的示例行是**未注释**的
# 「ROBOT_UPGRADE_API_URL=http://your-upgrade-server.com/api/check_update」，
# 于是每台老车的 /etc/robot-controller/env 里都留着它（2026-09-30 在 192.168.90.1
# 实测：该车 env 第 21 行正是这一行）。而环境变量优先级高于 config.yaml ⟹ 会永久
# 盖住 app_upgrade_api_url，update.sh --check 打到这个假域名（DNS 都解析不了）。
# 上面 §6.5 只在 env **不存在**时才生成 ⟹ 重装/升级都补不上，只能在这里清。
# **只认这两个已知占位符**、不做模糊匹配（与 §6.0 机型名迁移同一原则）：
# your-upgrade-server.com 是模板占位串、example.com 是 IANA 保留的示例域，两者都
# 不是真实服务；现场填的真实地址不匹配本模式，绝不会被误注释。
# 幂等：注释后不再匹配行首赋值形式，重复执行不产生二次改写。
_up_placeholder='^([[:space:]]*)ROBOT_UPGRADE_API_URL[[:space:]]*=[[:space:]]*(https?://your-upgrade-server\.com/api/check_update|https?://upgrade\.example\.com/api/check_update)[[:space:]]*$'
if [ -f "$ENV_DIR/env" ] && grep -qE "$_up_placeholder" "$ENV_DIR/env" 2>/dev/null; then
    sed -i -E "s,$_up_placeholder,\1# ROBOT_UPGRADE_API_URL=（模板示例占位符，不是真实升级服务器；已按 env.template 的约定整行注释，改用 config.yaml 的 app_upgrade_api_url）," "$ENV_DIR/env"
    log_warning "env 里的 ROBOT_UPGRADE_API_URL 是模板示例占位符，已整行注释"
    log_warning "  该键优先级高于 config.yaml，留着会永久盖住 app_upgrade_api_url（update.sh --check 会打到假域名）"
fi

# ── 6.6 内核 UDP 缓冲（DDS 点云链路必需）──
# 缺这个文件 = rmw_fastrtps_cpp 的 socket 接收缓冲只有出厂 net.core.rmem_default
# 212992（208KB）。点云约 60MB/s 全走 loopback UDP（start.sh 全局强制 UDPv4），
# 208KB 只够约 3ms 余量 → 消费端 socket 被打满 → 内核丢包 → 丢一片分片即整帧点云作废
# → LIO 输入残缺 → POSE_GATE 挡帧 / 定位跳变 / 建图残缺。
# 2026-09-30 在 192.168.90.1 实测：缺此文件的车上 30s 丢包率 9.49%、逐 socket drops 8.4e7、
# run_loc_online 空转 72.6% CPU；补上并重启后 0.0000% / drops 0 / CPU 6.3%。
# 资产随包分发（deploy/system/ 镜像目标机 /etc/sysctl.d/ 路径，已列入 build.py 的
# deploy_files）；这里落位到 /etc/sysctl.d/ 并 sysctl --system 生效。
# 幂等：已存在则不覆盖 —— 现场若自行调过值，以现场为准。
log_step "内核 UDP 缓冲（DDS 点云链路）"
_SYSCTL_DDS="/etc/sysctl.d/99-ros-dds.conf"
_SYSCTL_DDS_SRC="$SCRIPT_DIR/deploy/system/etc/sysctl.d/99-ros-dds.conf"
if [ -f "$_SYSCTL_DDS" ]; then
    log_info "已存在 $_SYSCTL_DDS（跳过）: rmem_max=$(sysctl -n net.core.rmem_max 2>/dev/null)"
elif [ -f "$_SYSCTL_DDS_SRC" ]; then
    install -D -m 644 "$_SYSCTL_DDS_SRC" "$_SYSCTL_DDS"
    sysctl --system >/dev/null 2>&1 || true
    log_success "已安装 $_SYSCTL_DDS（rmem/wmem = 4MB）"
else
    log_warning "未找到 $_SYSCTL_DDS_SRC，跳过内核缓冲固化"
    log_warning "  缺它时点云链路会持续内核 UDP 丢包（丢包率可达 9%+），请检查包完整性"
fi

# ── 6.7 日志轮转（防止日志无上限增长）──
# run_loc_online.log 增速约 9KB/s（~780MB/天，2026-09 曾涨到 678MB 撑爆根分区）；
# human_tracker.log 原名 1.3GB/天。这些日志都由 `>>`（O_APPEND）重定向写入，故规则用
# copytruncate —— 归档后截断原文件，写入端无需重启即可继续写，不会产生空洞。
# 资产随包分发（deploy/system/ 镜像目标机 /etc/ 路径，已列入 build.py 的 deploy_files）；
# 这里落位到 /etc/logrotate.d/robot-controller，由系统自带的 logrotate.timer 每日执行。
# 只保留这一条规则：2026-10-25 曾另发 human_tracker 单文件规则，与现场遗留的
# /etc/logrotate.d/robot-controller 对 logs/ros/human_tracker.log 重复登记，logrotate
# 报 duplicate entry 并把 robot-controller 整条跳过（2026-10-26 实测每天 failed），
# 所以这里顺手删掉旧规则，避免两处并存。
# 幂等：已存在则不覆盖 —— 现场若自行调过策略，以现场为准。
log_step "日志轮转"
_LR_RC="/etc/logrotate.d/robot-controller"
_LR_RC_SRC="$SCRIPT_DIR/deploy/system/etc/logrotate.d/robot-controller"
_LR_HT_OLD="/etc/logrotate.d/human_tracker"
if [ -f "$_LR_HT_OLD" ]; then
    rm -f "$_LR_HT_OLD"
    log_info "已移除旧规则 $_LR_HT_OLD（与 robot-controller 规则重复登记，会让 logrotate 每天失败）"
fi
if [ -f "$_LR_RC" ]; then
    log_info "已存在 $_LR_RC（跳过）"
elif [ -f "$_LR_RC_SRC" ]; then
    install -D -m 644 "$_LR_RC_SRC" "$_LR_RC"
    log_success "已安装 $_LR_RC（单文件 50M 轮转，保留 5 份并压缩）"
else
    log_warning "未找到 $_LR_RC_SRC，跳过日志轮转配置"
    log_warning "  缺它时 logs/ 会无上限增长（实测可达 780MB/天），请检查包完整性"
fi

# ── 7. 注册 systemd 服务 ──
log_step "注册 systemd 服务"
cp "$SCRIPT_DIR/deploy/robot-controller.service" "/etc/systemd/system/$SERVICE_NAME"
systemctl daemon-reload
log_success "服务已注册: $SERVICE_NAME"

# ── 8. 设置权限 ──
log_step "设置权限"
chown -R root:root "$INSTALL_DIR"
chmod -R 755 "$INSTALL_DIR"

if [ -n "$DATA_DIR" ]; then
    mkdir -p "$DATA_DIR"
    chmod 2777 "$DATA_DIR"
    log_info "外部数据目录: $DATA_DIR（权限 2777）"
else
    chmod -R 777 "$INSTALL_DIR/data"
fi

if [ -n "$LOG_DIR" ]; then
    mkdir -p "$LOG_DIR"
    chmod 2777 "$LOG_DIR"
    log_info "外部日志目录: $LOG_DIR（权限 2777）"
else
    chmod -R 777 "$INSTALL_DIR/logs"
fi

if [ -n "$MAP_DIR" ]; then
    mkdir -p "$MAP_DIR"
    chmod 2777 "$MAP_DIR"
    log_info "外部地图目录: $MAP_DIR（权限 2777）"
else
    chmod 2777 "$INSTALL_DIR/maps"
fi

chmod 644 "/etc/systemd/system/$SERVICE_NAME"
chmod 644 "$INSTALL_DIR/config/config.yaml"

# lightning 定位配置：loc_server（切图改 map_path）与 start.sh 4e-6（改点云主题）都要
# **就地改写**它，而 loc_server 以 linaro 身份运行 ⟹ 该文件须对 linaro 可写。
# 必须排在 §8 的 chmod -R 755 之后（放前面会被重置成 root 只读 ⟹ 切图后 map_path 写不进去）。
# 只放**文件**、不放目录写权限 —— 否则同目录的 config.yaml（现场配置真源）也会对 linaro 可写。
if [ -f "$INSTALL_DIR/config/lightning.yaml" ]; then
    chown linaro:linaro "$INSTALL_DIR/config/lightning.yaml" 2>/dev/null \
        || log_warning "lightning 配置属主未交还 linaro（本机无 linaro 用户?）"
    chmod 644 "$INSTALL_DIR/config/lightning.yaml"
    log_info "lightning 配置权限: linaro 可写（切图 / 换机型要就地改写它）"
fi

log_success "权限设置完成"

# ── 9. WiFi 热点（AP）+ 互联网共享 ──
# 装完即开一次：新车开箱就有热点（SSID = hl_<硬件设备编号>，网关 192.168.90.1），
# 平板连上后访问 http://192.168.90.1:8000，并经车机出网（LAN 通走 LAN，否则走 4G usb0）。
# net_ap.sh 同时建 wlan1 现场 WiFi 上行连接（内置三套：禾伦_5G / Ahl6666 / subei888，
# 可用 --sta-ssid/--sta-psk 只指定一套）—— 热点与现场 WiFi 并存（AP+STA），
# 三套都不在范围内也只告警、不影响安装。
# 三条约束：
#   1) 不硬失败 —— 非车机环境 / 没装 NetworkManager / 没有 wlan0，都不该让安装失败；
#   2) 幂等 —— 重跑本脚本不抖断已开的热点（net_ap.sh 自己比对参数，无变更不 down/up）；
#   3) 想关就用 net_ap.sh --off（但重跑本脚本会再打开，属刻意行为：装机状态以本脚本为准）。
log_step "WiFi 热点（AP）"
if [ ! -f "$INSTALL_DIR/deploy/net_ap.sh" ]; then
    log_warning "未找到 deploy/net_ap.sh，跳过热点配置"
elif [ ! -e /sys/class/net/wlan0 ]; then
    log_warning "本机无 wlan0，跳过热点配置"
elif bash "$INSTALL_DIR/deploy/net_ap.sh"; then
    log_success "热点已就绪（客户端访问 http://192.168.90.1:8000；现场 WiFi 上行见上方日志）"
else
    log_warning "热点配置失败（不影响安装），可稍后手动执行: sudo bash $INSTALL_DIR/deploy/net_ap.sh"
fi

# ── 9b. 雷达网口静态地址 ──
# 把雷达所在的物理有线网口配成车机侧静态地址（默认 192.168.3.50/24，无网关、never-default），
# 使车机与雷达（默认 192.168.3.135）同网段通信。这一步此前只存在于**镜像/产线**，产品侧
# 既不配也不查：缺它现场就报「雷达网络：eth0 已连通，但没有雷达网段地址」→ 雷达驱动绑定
# host_ip 失败 → 无点云 → 定位起不来（2026-10-14 在 192.168.90.1 实测）。net_lidar.sh
# 自动识别网口（本车队 eth1 / 仅 eth0 两种都有）、幂等（重跑不抖动）；与 §9 同约定：
# 非车机 / 无 NetworkManager / 识别不出网口都只告警，不让安装失败。
log_step "雷达网口（静态地址）"
if [ ! -f "$INSTALL_DIR/deploy/net_lidar.sh" ]; then
    log_warning "未找到 deploy/net_lidar.sh，跳过雷达网口配置"
elif bash "$INSTALL_DIR/deploy/net_lidar.sh"; then
    log_success "雷达网口已配置（地址见上方日志）"
else
    log_warning "雷达网口配置失败（不影响安装），可稍后手动执行: sudo bash $INSTALL_DIR/deploy/net_lidar.sh"
fi

# ── 10. 车机 headless 化（卸图形桌面 + 切 multi-user.target）──
# 首次安装即定形：桌面（xubuntu/xfce4/lightdm）对 ROS2 + robot-controller 毫无用处，
# 白占内存/磁盘，还多一层开机自启抢时序 —— 装完就卸掉，新车开箱即无桌面。
# 幂等（已 headless 直接报"无需处理"）；不硬失败：卸不掉只是多占资源，不该让安装失败。
log_step "车机 headless 化（卸图形桌面）"
if [ ! -f "$INSTALL_DIR/deploy/headless.sh" ]; then
    log_warning "未找到 deploy/headless.sh，跳过去桌面"
elif bash "$INSTALL_DIR/deploy/headless.sh" -y; then
    log_success "已去桌面（默认运行级别 multi-user.target，重启后仍为 headless）"
else
    log_warning "去桌面未完成（不影响安装），可手动执行: sudo bash $INSTALL_DIR/deploy/headless.sh -y"
fi

# ── 完成 ──
echo ""
echo "╔══════════════════════════════════════════════════════╗"
echo "║  安装完成！                                         ║"
echo "║                                                     ║"
echo "║  1. 编辑配置文件（主要配置）:                        ║"
echo "║     sudo nano $INSTALL_DIR/config/config.yaml        ║"
echo "║     修改后重启服务即可生效                            ║"
echo "║                                                     ║"
echo "║  2. 编辑ROS环境配置（如需）:                         ║"
echo "║     sudo nano $ENV_DIR/env                          ║"
echo "║                                                     ║"
echo "║  3. 启动服务:                                       ║"
echo "║     sudo systemctl enable $SERVICE_NAME              ║"
echo "║     sudo systemctl start $SERVICE_NAME               ║"
echo "║                                                     ║"
echo "║  4. 查看日志:                                       ║"
echo "║     sudo journalctl -u $SERVICE_NAME -f              ║"
echo "║                                                     ║"
echo "║  5. 查看状态:                                       ║"
echo "║     sudo systemctl status $SERVICE_NAME              ║"
echo "║                                                     ║"
echo "║  6. 使用外部可写目录（可选）:                        ║"
echo "║     sudo bash deploy/install.sh --map-dir=/path/maps ║"
echo "║     支持 --map-dir, --data-dir, --log-dir 参数       ║"
echo "║     外部目录自动设置 setgid 权限（2777）             ║"
echo "╚══════════════════════════════════════════════════════╝"
echo ""
