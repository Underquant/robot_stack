"""/api/v1/robot/lidar-offset-calib/{start,status,abort} —— 接口清单
「运动底盘」分组里的雷达标定部分。

接口清单写的是参考项目（lk_Ros2grinder）那套"两步标定"协议（step=spin 原地自转
解 lidar_x/lidar_y，step=straight 直线解 crab_deg 偏航角），那套协议背后有专门的
`app/services/lidar_offset_calib.py` 状态机、带开环直行/原地自转的实时控制。

robot_stack 已经有一套自己的标定工具（tools/calib/，见其 README）：
  calib_record.sh  一次性跑完整套"静止→正转→静止→反转→静止→前进→静止→后退→静止"
                    动作序列并录包（calib_motion.py 驱动，约 2 分钟，期间不可人工
                    插手，走 /cmd_vel_joy，受 safety_guard 限速/急停保护）
  calib_solve.py    对录好的 bag 离线求解，输出标定报告
  --apply           写回 mount.yaml（自动备份旧文件）

这是一套完整、离线、已验证的标定流程，不是接口清单假设的那套"实时双步"协议。
本文件不重新发明一套（没必要，功能已经做完了），而是把这套命令行工具包一层
进程管理 + 状态查询，作为 REST 接口暴露给 App：
  start   拉起 calib_record.sh（后台子进程，带超时保护），立即返回
  status  查询子进程是否还在跑、退出码、最近若干行输出
  abort   发 SIGINT 给子进程（calib_record.sh 内部已处理好 Ctrl-C：停止录包并退出）

标定完成后的"求解 + 应用"（calib_solve.py --apply）这一步本次不自动化——
标定报告需要人工核对（误差 < 1cm/0.3° 才算稳定，README 建议录 2~3 次），
自动套用一份没人看过的标定结果到 mount.yaml 风险较大，这里只给出报告路径，
由操作员自行决定是否应用。
"""
import asyncio
import re
import subprocess
import threading
import time
from pathlib import Path

from fastapi import APIRouter

from ..response import err_result, ok_result

router = APIRouter(prefix='/api/v1/robot/lidar-offset-calib')

_REPO_ROOT = Path(__file__).resolve().parents[3]   # src/rs_app_bridge/rs_app_bridge/routes/ -> 仓库根
_CALIB_SCRIPT = _REPO_ROOT / 'tools' / 'calib' / 'calib_record.sh'
_MAX_RUNTIME_SEC = 180.0   # calib_record.sh 正常约 2 分钟完成，给到 3 分钟硬超时保护


class _CalibJob:
    def __init__(self):
        self.lock = threading.Lock()
        self.proc: subprocess.Popen | None = None
        self.out_dir: str | None = None
        self.log_lines: list[str] = []
        self.started_at: float | None = None
        self._reader_thread: threading.Thread | None = None

    def start(self, out_dir: str | None) -> tuple[bool, str]:
        with self.lock:
            if self.proc is not None and self.proc.poll() is None:
                return False, 'a calibration run is already in progress'
            if not _CALIB_SCRIPT.exists():
                return False, f'calib script not found: {_CALIB_SCRIPT}'
            cmd = ['bash', str(_CALIB_SCRIPT)] + ([out_dir] if out_dir else [])
            self.proc = subprocess.Popen(
                cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True, bufsize=1, start_new_session=True)
            self.out_dir = out_dir
            self.log_lines = []
            self.started_at = time.monotonic()
            self._reader_thread = threading.Thread(target=self._drain_output, daemon=True)
            self._reader_thread.start()
            return True, f'calibration started (pid={self.proc.pid})'

    def _drain_output(self):
        proc = self.proc
        if proc is None or proc.stdout is None:
            return
        for line in proc.stdout:
            with self.lock:
                self.log_lines.append(line.rstrip())
                if len(self.log_lines) > 200:
                    self.log_lines = self.log_lines[-200:]
            if time.monotonic() - (self.started_at or 0) > _MAX_RUNTIME_SEC:
                self.abort()
                break

    def status(self) -> dict:
        with self.lock:
            if self.proc is None:
                return {'running': False, 'started': False}
            running = self.proc.poll() is None
            return {
                'running': running,
                'started': True,
                'pid': self.proc.pid,
                'exit_code': None if running else self.proc.returncode,
                'elapsed_sec': round(time.monotonic() - (self.started_at or 0), 1),
                'out_dir': self.out_dir,
                'recent_log': list(self.log_lines[-20:]),
            }

    def abort(self) -> tuple[bool, str]:
        with self.lock:
            if self.proc is None or self.proc.poll() is not None:
                return False, 'no calibration run in progress'
            import signal
            import os
            try:
                os.killpg(os.getpgid(self.proc.pid), signal.SIGINT)
            except ProcessLookupError:
                pass
            return True, 'abort signal sent'


_job = _CalibJob()


@router.post('/start')
async def calib_start(data: dict | None = None):
    out_dir = (data or {}).get('out_dir')
    if out_dir is not None:
        out_dir = str(out_dir)
        if not re.fullmatch(r'[\w./-]+', out_dir) or '..' in out_dir.split('/'):
            return err_result('out_dir 含非法字符或路径穿越（..），已拒绝')
    ok, message = await asyncio.to_thread(_job.start, out_dir)
    if ok:
        return ok_result(_job.status(), message=f'{message}；标定约需 2 分钟，'
                         '期间机器人会自动原地转圈+直线前后移动，请确保周围空旷无人。')
    return err_result(message)


@router.get('/status')
async def calib_status():
    return ok_result(_job.status())


@router.post('/abort')
async def calib_abort():
    ok, message = await asyncio.to_thread(_job.abort)
    if ok:
        return ok_result(_job.status(), message=message)
    return err_result(message)
