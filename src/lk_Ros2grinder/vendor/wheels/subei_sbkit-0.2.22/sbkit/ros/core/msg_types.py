#!/usr/bin/env python3
# -*- coding: utf-8 -*-
#
# 本文件由 core/ros_twist.py 拆出（2026-09-13）：动态 msg 类型映射工具。
# 原先三个模块级函数堆在 ros_twist.py 尾部, 与 TwistPublisher 节点无任何耦合,
# 逐行原样搬出, 逻辑未改:
#   _resolve_msg_class  按 '包/类名' 字符串定位 msg class
#   _dict_to_msg        dict → msg 对象 (递归)
#   _msg_to_payload     msg → python 原生类型
# ros_twist.py 仍从本模块转出这三个名字, 外部 import 路径不变。
#
# ⚠ 本文件在本包内, 属于需要 Cython 保护的模块:
#   本包下新建 .py 无需登记 —— 受保护清单已按目录自动推导
#   (见 deploy/cython_build.py 的 critical_modules), 部署时随编译删除
#   (部署链硬约束: 源码不落车)。


def _resolve_msg_class(type_str: str):
    """按 '包/类名' 字符串定位 msg class（找不到就抛 ImportError）"""
    # 常用映射表（加速，避免每次动态 import）
    _FAST = {
        "std_msgs/String": ("std_msgs.msg", "String"),
        "std_msgs/Int32": ("std_msgs.msg", "Int32"),
        "std_msgs/Int16": ("std_msgs.msg", "Int16"),
        "std_msgs/Float32": ("std_msgs.msg", "Float32"),
        "std_msgs/Empty": ("std_msgs.msg", "Empty"),
        "geometry_msgs/Twist": ("geometry_msgs.msg", "Twist"),
        "geometry_msgs/Vector3": ("geometry_msgs.msg", "Vector3"),
        "geometry_msgs/Point": ("geometry_msgs.msg", "Point"),
        "geometry_msgs/Point32": ("geometry_msgs.msg", "Point32"),
        "geometry_msgs/Polygon": ("geometry_msgs.msg", "Polygon"),
        "geometry_msgs/PolygonStamped": ("geometry_msgs.msg", "PolygonStamped"),
        "geometry_msgs/PoseStamped": ("geometry_msgs.msg", "PoseStamped"),
        "geometry_msgs/PoseWithCovarianceStamped": ("geometry_msgs.msg", "PoseWithCovarianceStamped"),
        "geometry_msgs/Quaternion": ("geometry_msgs.msg", "Quaternion"),
        "std_msgs/Header": ("std_msgs.msg", "Header"),
        "nav_msgs/Path": ("nav_msgs.msg", "Path"),
    }
    if type_str in _FAST:
        module_name, class_name = _FAST[type_str]
    else:
        if "/" not in type_str:
            raise ValueError(f"无效 msg 类型: {type_str}（期望 包/类名）")
        module_name, class_name = type_str.split("/", 1)
        module_name = f"{module_name}.msg"
    import importlib
    mod = importlib.import_module(module_name)
    return getattr(mod, class_name)

def _dict_to_msg(type_str: str, payload: dict):
    """把 dict 按 type_str 递归转成 ROS2 msg 对象"""
    cls = _resolve_msg_class(type_str)
    if not isinstance(payload, dict):
        raise TypeError(f"publish 期望 dict 作为 {type_str} 的 payload，实际 {type(payload).__name__}")
    obj = cls()
    for k, v in payload.items():
        if not hasattr(obj, k):
            continue
        cur = getattr(obj, k, None)
        if isinstance(v, dict):
            # 嵌套：需要先判断 cur 的真实类型再递归
            # 注意：模块名如 geometry_msgs.msg._vector3，取包名用 split('.msg')[0]
            # （不能用 replace('.msg','')，会把模块名中的 _vector3 前的 .msg 删掉后
            #  残留成 geometry_msgs._vector3，再拼 .msg 就找不到模块了）
            ncls = type(cur)
            pkg_name = ncls.__module__.split(".msg")[0]
            inner = _dict_to_msg(f"{pkg_name}/{ncls.__name__}", v)
            setattr(obj, k, inner)
        elif isinstance(v, list):
            # 列表字段：每个元素 dict → 递归；基本类型 → 直接
            out = []
            for item in v:
                if isinstance(item, dict):
                    etype_name = None
                    # 尝试猜元素类型：list[Point] -> Point，等等
                    try:
                        import typing
                        hints = typing.get_type_hints(type(cur)) if hasattr(typing, 'get_type_hints') else {}
                        field_type = hints.get(k)
                        if hasattr(field_type, '__origin__') and field_type.__origin__ is list:
                            arg = field_type.__args__[0]
                            pkg_name = arg.__module__.split(".msg")[0]
                            etype_name = f"{pkg_name}/{arg.__name__}"
                    except Exception:
                        pass
                    if etype_name is None:
                        raise TypeError(
                            f"list 字段 {k} 元素类型无法推断，请先建一个空实例，或在 payload 里提供基本类型列表")
                    out.append(_dict_to_msg(etype_name, item))
                else:
                    out.append(item)
            setattr(obj, k, out)
        else:
            # 基本类型直接赋值
            setattr(obj, k, v)
    return obj

def _msg_to_payload(type_str: str, msg):
    """把 ROS msg 反序列化成 python 原生类型（get_last_message 用）"""
    # 常见情况直接读 .data
    if type_str in ("std_msgs/String", "std_msgs/Int32", "std_msgs/Float32",
                    "std_msgs/Float64", "std_msgs/Int16", "std_msgs/Int64",
                    "std_msgs/Bool", "std_msgs/UInt8"):
        return msg.data
    if type_str == "std_msgs/Empty":
        return None
    # 默认：返回 msg 对象本身（调用方自行访问字段）
    return msg

