"""
清扫作业记录路由

接口：
  GET /api/v1/sweep/records?limit=20  最近清扫记录列表（含进行中状态）
"""

from fastapi import APIRouter, Depends

from app.services import sweep_record
from sbkit import get_current_user, ok_result

router = APIRouter(prefix="/api/v1/sweep")


@router.get("/records")
async def sweep_records(limit: int = 20, current_user: dict = Depends(get_current_user)):
    """最近清扫记录（按开始时间倒序）"""
    limit = max(1, min(int(limit), 100))
    rows = sweep_record.get_records(limit)
    return ok_result({
        "total": len(rows),
        "records": [sweep_record.to_dict(r) for r in rows],
    })
