"""ROS2 包内自包含的原子文件写入。"""

from __future__ import annotations

import json
import os
from typing import Any


def atomic_write_text(path: str, text: str) -> None:
    """原子写文本：同目录临时文件 + ``os.replace``。

    保留两项现场兼容行为：

    * 目标是软链时就地写穿透，避免 ``os.replace`` 把软链本身替换掉；
    * 目标目录不可写时退化为就地写，保证只有目标文件写权限的场景仍可更新配置。
    """

    if os.path.islink(path):
        with open(path, "w", encoding="utf-8") as handle:
            handle.write(text)
        return

    tmp = f"{path}.tmp"
    try:
        with open(tmp, "w", encoding="utf-8") as handle:
            handle.write(text)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(tmp, path)
    except OSError:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        with open(path, "w", encoding="utf-8") as handle:
            handle.write(text)


def atomic_write_json(path: str, value: Any, *, indent: int | None = None) -> None:
    """原子写 JSON，保持 UTF-8 中文可读。"""

    atomic_write_text(
        path,
        json.dumps(value, ensure_ascii=False, indent=indent),
    )


__all__ = ["atomic_write_json", "atomic_write_text"]
