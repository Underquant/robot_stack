"""机型 profile + 雷达型号表 —— 型号差异的唯一收口处

设计：差异**不散落在 if 里**，而是集中成两份声明式表
    config/models/<robot_type>.yaml    机型 profile，文件名 = robot_type
    config/models/lidars.yaml          雷达型号表，**与机型无关**（按台装配决定）

  config/config.yaml 的 robot_type  ──► 机型 profile   （参数表模板 / 业务模块 / 头数 / 点云主题 / 参数默认值）
  config/config.yaml 的 lidar_type   ──► 雷达型号表一项（launch 名 / config 名）

两条链互不相干：同一个机型可以装不同型号的雷达，同一个雷达型号也能装在多个机型上。
雷达 IP **不在这两条链里**：它跟型号无关，同型号装在不同车上可以不同，
属「每台各自」的现场配置，放 config/config.yaml 的 lidar_ip。

本文件是叶子依赖（只读 yaml，不 import 上层工程任何模块），
由调用方调用 resolve_model(robot_type) / resolve_lidar(...) 完成解析 ——
机型 profile 可在**导入期**解析一次、运行期经 MQTT `configWrite` 改机型时再解析一次；
取值不合法的机型一律拒绝，故 resolve_model 必须保持 fail-fast。

加载失败（机型文件缺失 / 键拼错 / 多写了键 / 雷达型号名未知）**一律抛异常、不做兜底**：
静默降级的故障表现是「车按错误型号启动、点云链断」，比启动即失败难查得多
（同上层工程模块注册表里 action 同名冲突的 fail-fast 策略）。
"""

import os
from typing import Optional

try:
    import yaml
except ImportError:  # 与 sbkit.common.config.config_utils 同一降级策略
    yaml = None

from ..common.config.config_utils import get_project_root

# 机型 profile 目录覆盖值：由调用方经 set_models_dir() 注入（未注入时用 <工程根>/config/models）
_MODELS_DIR_OVERRIDE: Optional[str] = None
# 雷达型号表的文件名（不含扩展名）—— 它不是机型，列机型时要排掉
LIDARS_NAME = "lidars"


def models_dir() -> str:
    """机型 profile 目录（<工程根>/config/models），可被 set_models_dir() 覆盖。"""
    if _MODELS_DIR_OVERRIDE:
        return _MODELS_DIR_OVERRIDE
    return os.path.join(get_project_root(), "config", "models")


def set_models_dir(path: str) -> None:
    """由调用方注入机型 profile 目录（便于把 profile 放在工程外）。"""
    global _MODELS_DIR_OVERRIDE
    _MODELS_DIR_OVERRIDE = os.path.abspath(path) if path else None


def lidars_file() -> str:
    return os.path.join(models_dir(), "lidars.yaml")


# 必填键 —— 少写报错；**多写同样报错**：写了却不被任何代码消费是「隐性知识」，
# 本仓库已为「脚本里带了参数、启动点没带」这类不同步吃过亏（见 robot_param_apply.py）。
_MODEL_KEYS = ("params_prefix", "modules", "heads", "lidar_topic", "defaults")
# 机型参数默认值（profile 的 defaults 段）的键 —— 与上层工程的机型参数模块同名参数一一对应，
# 消费端是参数页的「默认值 / 恢复默认值」。多写同样报错：写了却不被任何页面消费是隐性知识。
_DEFAULTS_KEYS = ("lidar_x", "lidar_y", "lidar_z",
                  "obstacle_threshold", "decel_distance", "emergency_distance")
# 只收「型号差异」本身：型号等价于一对文件名。雷达 IP 与型号无关（见文件头），
# 放这里就会被 install/update 的整目录覆盖冲掉现场值，故不设该键、也不接受写。
_LIDAR_KEYS = ("launch", "config")


def _read_yaml(path):
    if yaml is None:
        raise RuntimeError("缺少 PyYAML，无法读取机型配置: %s" % path)
    if not os.path.isfile(path):
        raise FileNotFoundError("机型配置文件不存在: %s" % path)
    with open(path, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    if not isinstance(data, dict):
        raise ValueError("%s 顶层必须是映射（got %s）" % (path, type(data).__name__))
    return data


def _check_keys(data, keys, path, what):
    missing = [k for k in keys if k not in data]
    if missing:
        raise ValueError("%s 缺少%s必填键: %s" % (path, what, ", ".join(missing)))
    unknown = sorted(k for k in data if k not in keys)
    if unknown:
        raise ValueError("%s 含未知%s键: %s（拼错会静默不生效，故直接报错）"
                         % (path, what, ", ".join(unknown)))


def load_lidars():
    """雷达型号表 {型号名: {launch, config}}"""
    raw = _read_yaml(lidars_file())
    out = {}
    for name, item in raw.items():
        where = "%s[%s]" % (lidars_file(), name)
        if not isinstance(item, dict):
            raise ValueError("%s 必须是映射" % where)
        _check_keys(item, _LIDAR_KEYS, where, "雷达型号")
        out[name] = dict(item)
    if not out:
        raise ValueError("雷达型号表为空: %s" % lidars_file())
    return out


def resolve_lidar(name):
    """按型号名取雷达型号表一项 → {"launch", "config"}

    型号名来自 config/config.yaml 的 lidar_type（**不是**机型 profile）：雷达与机型无关。
    名字不在表里就抛异常，不退回任何型号 —— 退错型号的表现是点云链断，不好查。
    """
    lidars = load_lidars()
    if name not in lidars:
        raise ValueError("雷达型号 %r 不在雷达型号表中（可选: %s）"
                         % (name, ", ".join(sorted(lidars))))
    return dict(lidars[name])


def resolve_model(robot_type):
    """按机型名加载 profile

    返回 {"profile": {…}, "profile_path": str, "heads": int}
    任何一项不合法都抛异常，调用方不要吞。
    """
    path = os.path.join(models_dir(), "%s.yaml" % robot_type)
    profile = _read_yaml(path)
    _check_keys(profile, _MODEL_KEYS, path, "机型 profile")

    if not isinstance(profile["params_prefix"], str) or not profile["params_prefix"]:
        raise ValueError("%s 的 params_prefix 必须是非空字符串" % path)
    mods = profile["modules"]
    if not isinstance(mods, list) or not all(isinstance(m, str) and m for m in mods):
        raise ValueError("%s 的 modules 必须是非空字符串列表" % path)
    heads = profile["heads"]
    # bool 是 int 的子类，True 会被当成 1 头 —— 显式挡掉
    if isinstance(heads, bool) or not isinstance(heads, int) or heads < 1:
        raise ValueError("%s 的 heads 必须是正整数（执行头数，现场有 1/2/3 头机型），got %r"
                         % (path, heads))
    # lidar_topic 只校验、不单独返回（profile 里本就带着它）：消费端是 start.sh 的
    # awk（4e-0b 派生 Fast-LIO 配置 / 4e-6 改 lightning 配置），后端不用该值。
    # 但格式必须在这校验：得是绝对 topic 名 —— 写成 lidar/lidar 这种相对名 ROS 会
    # 自己补成 /lidar/lidar，订阅端静默收不到点云，起不来的代价远小于
    # 「建图收不到数据还查不出原因」。
    topic = profile["lidar_topic"]
    if not isinstance(topic, str) or not topic.startswith("/") or len(topic) < 2:
        raise ValueError("%s 的 lidar_topic 必须是 / 开头的绝对 topic 名，got %r" % (path, topic))

    # 机型参数默认值：键集与数值类型都必须合法 —— 消费端直接按 key 取值并塞进参数页字段，
    # 缺键会在读取默认值时 KeyError、类型不对会让「恢复默认值」落进校验失败的怪圈。
    defaults = profile["defaults"]
    if not isinstance(defaults, dict):
        raise ValueError("%s 的 defaults 必须是映射（机型参数默认值）" % path)
    _check_keys(defaults, _DEFAULTS_KEYS, path + " 的 defaults", "机型参数默认值")
    for k, v in defaults.items():
        # bool 是 int 的子类，True 会被当成 1 —— 与上面 heads 同样显式挡掉
        if isinstance(v, bool) or not isinstance(v, (int, float)):
            raise ValueError("%s 的 defaults.%s 必须是数值，got %r" % (path, k, v))

    return {"profile": profile, "profile_path": path, "heads": heads}


def list_models() -> list:
    """可选机型名（config/models/ 下的 <机型>.yaml，文件名即 robot_type），排序返回

    供 `_fieldMeta` 给平台 / App 渲染机型选择器（协议 05 § configWrite 的 `robot_type`）：
    机型**只让选、不让填** —— 填错的表现是点云链断、车动不了。
    这里只列名字、不校验内容：profile 内容不合法时由 resolve_model 在写入时报错。
    """
    try:
        names = [f[:-len(".yaml")] for f in os.listdir(models_dir()) if f.endswith(".yaml")]
    except OSError:
        return []
    return sorted(n for n in names if n != LIDARS_NAME)


# ── profile 落成运行期状态，支持回滚（供调用方按需使用） ──

_current_profile: Optional[dict] = None
_current_robot_type: Optional[str] = None


def apply_profile(robot_type: str) -> dict:
    """加载并落成指定机型 profile，返回 resolve_model() 的结果。

    同时记录「当前机型」，旧值可通过 rollback_profile() 恢复。
    注意：本函数只做「库内状态」的记录，不写上层工程模块常量 ——
    上层需按返回值自行 `_assign(...)`（边界原则 2/6）。
    """
    global _current_profile, _current_robot_type
    resolved = resolve_model(robot_type)
    _current_profile = resolved
    _current_robot_type = robot_type
    return resolved


def current_profile() -> Optional[dict]:
    """当前生效的 profile（未 apply 过则为 None）。"""
    return _current_profile


def current_robot_type() -> Optional[str]:
    """当前生效的机型名（未 apply 过则为 None）。"""
    return _current_robot_type


def rollback_profile(previous: Optional[dict] = None,
                     previous_robot_type: Optional[str] = None) -> None:
    """回滚到指定 profile；不传则清空当前状态。"""
    global _current_profile, _current_robot_type
    _current_profile = previous
    _current_robot_type = previous_robot_type
