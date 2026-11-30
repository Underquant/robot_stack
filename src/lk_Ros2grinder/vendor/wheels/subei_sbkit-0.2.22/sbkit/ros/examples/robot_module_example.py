"""业务模块参考实现 —— 库内不入库业务代码，仅保留最小可读示范。

新主控接入一个新业务模块的步骤：
  1. 仿照本文件写 ``<你的模块>.py``，导出 ``MODULE = ModuleBase(...)``；
  2. 在启动时把 ``MODULE`` 交给 ``sbkit.cloud`` 的注册表登记；
  3. 分派由 ``sbkit.cloud`` 的 action 分派骨架完成 —— 库内不含任何业务表。

本文件是**参考示范**，不属于库的运行时导入面（``examples/`` 不被任何 ``__init__.py``
引用），也不随 ``sbkit.ros`` 一起被 Cython 编译。原车机侧的具体业务模块随现有主控
留在 ``Ros2/``，不复制入库。
"""

from sbkit.cloud import ModuleBase, cmd_of, err, ok


def _handle_query(payload: dict) -> dict:
    """示例 action：查询一条计数（中性示范，不含任何机型 / 业务域字样）

    入参 ``payload`` 是云端下发的原始报文（已解 JSON）；返回值是可直接回给云端的 dict。
    约定：成功用 ``ok(action, cmd, extra)``，失败用 ``err(action, cmd, message, code=...)``。
    """
    action = "example_query"
    cmd = cmd_of(payload)
    offset = payload.get("offset", 0)
    if isinstance(offset, bool) or not isinstance(offset, int) or offset < 0:
        return err(action, cmd, "offset 必须是不小于 0 的整数", code=400)
    # 真实实现里在这里读库 / 读状态；此处只回一个空列表，示范应答口径
    return ok(action, cmd, {"count": 0, "offset": offset, "items": []})


# ── 模块自描述元数据 ──
# name    模块注册名（唯一键）
# label   中文名，用于报错文案（未知{label}指令）与能力清单（{label}专用指令）
# summary 能力清单，拼进 subscribeList 的 commands.description
# example subscribeList 的 commands 里的示例报文
# actions action → 处理器；**键顺序即报错文案里"支持 …"列表的顺序**
MODULE = ModuleBase(
    name="example",
    label="示例",
    summary="示例专用指令：查询计数",
    example='{"action":"example_query","cmd":"0x9901","offset":0}',
    actions={
        "example_query": _handle_query,
    },
)
