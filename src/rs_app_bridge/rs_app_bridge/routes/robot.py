"""机器人基本信息：对应乙方 robot.py 的 GET /api/v1/robot/info。

App 首页侧边栏用它显示机型（见 api-usage.md 6.5），返回 data 至少含
robot_type / robot_model。数据源为本机 config/config.yaml（用户可现场编辑），
路径优先取 RS_CONFIG_FILE，否则按 WS 环境变量/仓库根推导，与 robot.sh 一致。
读取失败时返回空串而不是 500，避免首页因为配置文件暂时不可用整体报错。
"""
import os
from pathlib import Path

import yaml
from fastapi import APIRouter

from .. import map_store as ms
from ..response import ok_result

router = APIRouter(prefix='/api/v1')


def config_path() -> Path:
    p = os.environ.get('RS_CONFIG_FILE')
    if p:
        return Path(p)
    return Path(ms._default_ws()) / 'config' / 'config.yaml'


def _simulation() -> bool:
    return os.environ.get('RS_SIMULATION', '').lower() in ('true', '1', 'yes')


@router.get('/robot/info')
async def robot_info():
    cfg = {}
    try:
        with open(config_path(), encoding='utf-8') as f:
            cfg = yaml.safe_load(f) or {}
        if not isinstance(cfg, dict):
            cfg = {}
    except (OSError, yaml.YAMLError):
        pass  # 配置缺失/格式错误时仍回包，字段留空由 App 端兜底

    return ok_result({
        'robot_type': str(cfg.get('robot_type') or ''),
        'robot_model': str(cfg.get('robot_model') or ''),
        'robot_name': str(cfg.get('robot_name') or ''),
        'device_id': str(cfg.get('device_id') or ''),
        'lidar_type': str(cfg.get('lidar_type') or ''),
        'simulation': _simulation(),
    })
