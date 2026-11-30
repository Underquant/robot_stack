#!/usr/bin/env python3
# -*- coding: utf-8 -*-
#
# 本文件由 path_follower.py 拆出（2026-09-13）：作业路径 / 实走轨迹记录。
# 原先以一组 _rec_* 方法挂在上游 fork 来的 PathFollower 节点里, 与路径跟踪逻辑
# 无关, 逐行原样搬出为 mixin（方法体一行未改, 缩进不变）:
#   JobRecorderMixin: _rec_open / _rec_write / _rec_close / _rec_plan / _rec_seg / _rec_track
# PathFollower 改为 class PathFollower(JobRecorderMixin, Node), 实例属性与行为不变
# (self._rec_* 状态字段仍在 PathFollower.__init__ 初始化)。
import json
import os
import time
from datetime import datetime

from robot_actions.paths import logs_dir

# ---- 作业路径与实走轨迹记录 ----
# 一次作业一个文件, 记三类内容(JSONL, 一行一条, 每条 flush 落盘 —— 车机断电/被 kill
# 也能保住已经跑过的部分):
#   plan  整条规划路径(弓字形, 来自 /full_path; 每次重算追加一条)
#   seg   逐段下发的执行路径(来自 /global_path, 区域作业是逐段发的)
#   track 实际行走位姿(按 _REC_TRACK_HZ 采样 /odom_base), 带段号与状态机状态
# 文件在收到 /full_path(框选/选方案)时创建, "结束作业"清空 /full_path 时收尾并封存,
# "停止"只关句柄、文件名保留 —— 所以"暂停→继续"仍写同一个文件。
# 目录可用 JOB_PATH_REC_DIR 覆盖; 建目录/写盘失败只提示一次, 绝不影响跑路径。
# 默认落点走 robot_actions.paths.logs_dir()(env > config.yaml dir_log > 安装根/logs),
# 不再写死 ~/sb/v2.0/logs —— 现场若改了 dir_log, 写死会让作业记录落到别处,
# 与 paths.py 头注释记的"日志/地图目录分裂"是同一个坑。
_REC_DIR = os.environ.get('JOB_PATH_REC_DIR') or os.path.join(logs_dir(), 'job_path')
_REC_TRACK_HZ = 5.0     # 实走位姿采样率 (Hz): 30mm/s 下每点约 6mm, 足够还原轨迹


class JobRecorderMixin:
    """作业路径 / 实走轨迹记录（见模块头说明; 由 path_follower.PathFollower 混入）"""

    # ============================================================
    #  作业记录 (规划路径 + 逐段执行路径 + 实走位姿)
    # ============================================================

    def _rec_open(self, reason: str):
        """打开本次作业的记录文件(已打开则不动)。失败只提示一次, 不影响跑路径。"""
        if self._rec_fp is not None:
            return
        try:
            if not os.path.isdir(_REC_DIR):
                os.makedirs(_REC_DIR, exist_ok=True)
            if self._rec_path is None:
                # 文件名即作业起始时刻, 便于和 App/后端日志对齐
                ts = datetime.now().strftime('%Y%m%d_%H%M%S')
                self._rec_path = os.path.join(_REC_DIR, f'job_{ts}.jsonl')
                self._rec_seq = 0
                self._rec_pts = 0
            self._rec_fp = open(self._rec_path, 'a', encoding='utf-8')
            print(f'[REC] 开始记录作业: {self._rec_path} ({reason})', flush=True)
        except Exception as e:
            self._rec_fp = None
            if not self._rec_warned:
                self._rec_warned = True
                print(f'[REC] 作业记录不可用({e}), 已跳过记录(不影响路径跟踪)', flush=True)

    def _rec_write(self, obj: dict):
        """写入一行并 flush; 返回是否真正写成功。"""
        if self._rec_fp is None:
            return False
        try:
            self._rec_fp.write(json.dumps(obj, ensure_ascii=False) + '\n')
            self._rec_fp.flush()   # 每条立即落盘: 断电/被 kill 也能留下已跑的部分
            return True
        except Exception:
            self._rec_fp = None
            return False

    def _rec_close(self, reason: str, reset: bool = False):
        """收尾当前记录。reset=True 表示作业彻底结束(下次另起新文件);
        reset=False 表示暂停(保留文件名, 继续时接着写同一文件)。"""
        closed_path = self._rec_path
        wrote_footer = False
        footer = {
            't': 'end' if reset else 'pause',
            'ts': round(time.time(), 3),
            'reason': reason,
            'samples': self._rec_pts,
        }
        fp = self._rec_fp
        if fp is not None:
            wrote_footer = self._rec_write(footer)
            try:
                fp.close()
            except Exception:
                pass
        elif reset and self._rec_path is not None:
            # 完成时通常已由 /segment_progress=100% 封存, region_server 随后仍发
            # cmd=stop; 未完成暂停后再结束也会走到这里, 必须补写 end, 否则下次作业
            # 会把这个旧文件当成可续写文件。
            try:
                with open(self._rec_path, 'a', encoding='utf-8') as fp:
                    fp.write(json.dumps(footer, ensure_ascii=False) + '\n')
                    fp.flush()
                wrote_footer = True
            except Exception:
                pass
        if wrote_footer:
            print(f'[REC] 收尾: {closed_path} ({reason}, 实走 {self._rec_pts} 点)', flush=True)
        self._rec_fp = None
        if reset:
            self._rec_path = None
            self._rec_seq = 0
            self._rec_pts = 0

    def _rec_plan(self, pts, src: str):
        """记一条规划路径(整条弓字形, 由 /full_path 下发; 重算一次追加一条)"""
        if self._rec_fp is None:
            return
        self._rec_write({
            't': 'plan', 'ts': round(time.time(), 3), 'src': src, 'frame': 'map',
            'n': len(pts),
            'pts': [[round(float(x), 4), round(float(y), 4)] for x, y in pts],
        })

    def _rec_seg(self, pts):
        """记一段下发执行的路径 —— 区域作业的 /global_path 是逐段发的"""
        if self._rec_fp is None:
            return
        self._rec_seq += 1
        self._rec_write({
            't': 'seg', 'ts': round(time.time(), 3), 'n': self._rec_seq, 'frame': 'map',
            'npts': len(pts), 'state': self.state,
            'pts': [[round(float(x), 4), round(float(y), 4)] for x, y in pts],
        })

    def _rec_track(self):
        """按 _REC_TRACK_HZ 采样实际行走位姿(只在作业进行中记, 暂停/预览不记)

        IDLE 一律不记: 走完最后一段后 master_running 仍为 True(要等"结束作业"清现场
        才收尾), 若不拦, 结尾的怠速等待与事后手动驾驶都会被当成作业轨迹追加进记录
        (2026-09-13 实测: 记录末点落在起点附近而非段尾, 就是手动测试被记进去了)。
        """
        if self._rec_fp is None or not self.master_running or self.robot_x is None:
            return
        if self.state == 'IDLE':
            return
        now = time.monotonic()
        if now - self._rec_last < 1.0 / _REC_TRACK_HZ:
            return
        self._rec_last = now
        self._rec_pts += 1
        self._rec_write({
            't': 'track', 'ts': round(time.time(), 3),
            'x': round(float(self.robot_x), 4),
            'y': round(float(self.robot_y), 4),
            'yaw': round(float(self.robot_yaw), 4),
            'seg': self._rec_seq, 'state': self.state,
        })
