#!/usr/bin/env python3
# -*- coding: utf-8 -*-
#
# 本文件由 state/robot_state.py 拆出（2026-09-13）：状态层的基础定义。
# 原先堆在 robot_state.py 顶部的"与 RobotState 类无关"的公共件, 逐行原样搬出:
#   _locked_prop / _locked_prop_ro / _locked_prop_autosave  线程安全 property 工厂
#   _normalize_angle                                        角度归一化到 [-pi, pi]
#   RobotMode / RobotStatus                                 模式 / 运行状态枚举
# robot_state.py 仍从本模块转出这些名字, 外部 import 路径不变
# (例如 state/robot_actions.py 的 `from .robot_state import _locked_prop`,
#  state/__init__.py 的 `from .robot_state import RobotMode, RobotStatus`)。
#
# ⚠ 本文件在本包内, 属于需要 Cython 保护的模块:
#   新增 .py 必须同步 deploy/cython_build.py 的 CRITICAL_MODULES, 否则部署后
#   源码不会随编译删除 (部署链硬约束: 源码不落车)。
import math
from enum import Enum


def _locked_prop(storage: str, cast=None, doc=None):
    """生成读写皆加锁的 property。"""
    def getter(self):
        with self._lock:
            return getattr(self, storage)
    def setter(self, value):
        with self._lock:
            if cast:
                value = cast(value)
            setattr(self, storage, value)
    return property(getter, setter, doc=doc)


def _locked_prop_ro(storage: str, doc=None):
    """生成只读（仅 getter 加锁）的 property。"""
    def getter(self):
        with self._lock:
            return getattr(self, storage)
    return property(getter, doc=doc)


def _locked_prop_autosave(storage: str, cast=None, doc=None):
    """生成读写加锁的 property，setter 完成后自动持久化。"""
    def getter(self):
        with self._lock:
            return getattr(self, storage)
    def setter(self, value):
        with self._lock:
            if cast:
                value = cast(value)
            setattr(self, storage, value)
            self._auto_save()
    return property(getter, setter, doc=doc)


def _normalize_angle(angle: float) -> float:
    """把角度归一化到 [-pi, pi]"""
    while angle > math.pi:
        angle -= 2 * math.pi
    while angle < -math.pi:
        angle += 2 * math.pi
    return angle


class RobotMode(Enum):
    """机器人运行模式 — 互斥，同时只能处于一种"""
    IDLE = "idle"              # 空闲（默认），只有空闲才能切换其他模式
    MANUAL = "manual"          # 手动控制
    MAPPING = "mapping"        # 建图
    NAVIGATION = "navigation"  # 导航（点选目标点）
    JOB = "job"                # 区域作业/断点续打（"路径中"）
    CHARGING = "charging"      # 充电中
    # 固件升级独占（协议 09 § 运行态门禁）：**不可由平台写入**，只由 firmware/upgrade op=start
    # 置位、由刷写重启 / abort / 清理 failed 退出；期间除 firmware/* 外一切 action 回 4003
    UPGRADING = "upgrading"


class RobotStatus(Enum):
    """机器人运行状态 — 反映 ROS/底盘是否正常工作"""
    ONLINE = "online"          # 一切正常
    OFFLINE = "offline"        # ROS 未初始化
    ABNORMAL = "abnormal"      # ROS 异常（executor 崩溃等）

