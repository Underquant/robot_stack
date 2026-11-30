#!/usr/bin/env python3
"""把包内配置里的新增键补进现场配置（安装/升级期调用）。

五类落点，五种模式（模板格式决定模式）：

1. **扁平**（默认）：`config/config.yaml` —— 只比顶层键，缺的键连同注释追加到文件末尾。
2. **嵌套**（`--nested`）：`config/lightning.yaml`、hl_ws 的 `odom_offset.yaml`、
   ws_livox 的 FAST-LIO yaml —— 按缩进层级比 key，缺的键插回它所属的段里（新段整块插入）。
   lightning 的 C++ 侧 `YAML_IO::GetValue` 没有默认值，靠 try-catch 兜底：读不到就「静默关闭
   该功能」，不报错。
3. **json**（`--json`）：ws_livox 的 `livox_ros_driver2` 配置（雷达 IP / 外参所在文件）——
   按对象递归比 key，缺的键用模板值补上；**列表不合并**（`lidar_configs` 是每台车一份的
   标定数组，按索引合并语义不成立）。现场已有值 / 顺序一律不动。
4. **env**（`--env`）：`/etc/robot-controller/env` —— `KEY=VALUE` 逐行；模板里紧邻键上方
   任意一行带 `# @no-fill` 的跳过（每台各自的值，如 ROBOT_DEVICE_ID，不能代填）。
5. **ini**（`--ini`）：`/etc/systemd/system/robot-controller.service` —— 按 `[Section]` + `Key=`
   两级比，缺的键插回所属段，缺的段整段追加；`--substitute 旧=新` 用于把模板里的固定安装
   路径换成实际安装目录。

为什么需要：这些配置都是**持久化**的 —— update.sh 第 3(b) 步用旧备份把 config 目录整体恢复，
env / systemd 单元则「不存在才创建」，新版本加的键永远进不来。以前每加一个键就手写一段
「if 缺键 then 追加」的 bash，漏一个就是静默故障（先例：platform_http_host 缺失 → 签到 /
日志上报 / OTA 全不跑；lightning 的 wheel_odom 段缺失 → 轮式里程计兜底在 2.1→2.2 升级的
车上一律不生效，日志只有一行 WARNING；env 缺 FASTDDS_BUILTIN_TRANSPORTS → DDS 隔离；
odom_offset.yaml 的 ema_tau 被旧文件整份盖掉 → 文件与实际生效参数不一致）。

做法：以**包内模板为唯一真源**，只补「模板有、现场没有」的键，现场已有的键一律不动（现场值优先）。
插入的是模板原样的行（含注释），所以现场改过的值、缩进、注释都不受影响。幂等，可重复执行。

以后新增配置项：只在模板里加一行，脚本/升级流程都不用改（不需要再补 bash 分支）。

用法::

    python3 ensure_config_keys.py --package-config <包内 config.yaml> --target <现场 config.yaml>
    python3 ensure_config_keys.py --nested --package-config <包内 default_livox.yaml> \\
        --target <现场 lightning.yaml>
    python3 ensure_config_keys.py --json --package-config <包内 MID360_config.json> \\
        --target <现场 MID360_config.json>
    python3 ensure_config_keys.py --env --package-config <包内 env.template> \\
        --target /etc/robot-controller/env
    python3 ensure_config_keys.py --ini --substitute /opt/robot-controller=/opt/xxx \\
        --package-config <包内 robot-controller.service> \\
        --target /etc/systemd/system/robot-controller.service
    python3 ensure_config_keys.py ... --dry-run    # 只列出将补的键，不写盘

退出码恒为 0（除 IO 失败 / 补丁自检不通过）：升级流程不因补键失败而中断，缺键的后果由调用方告警。
"""

import argparse
import copy
import json
import os
import re
import sys
import tempfile
from pathlib import Path

# 顶层键行：column 0 的 `key:`（缩进行是嵌套键，只用于扁平模式）
_KEY_RE = re.compile(r"^([A-Za-z_][\w]*)\s*:")
# 任意层级的键行：`<缩进>key:`（列表项 `- x` 与续行不匹配）
_ENTRY_RE = re.compile(r"^(?P<indent>[ ]*)(?P<key>[A-Za-z_][\w\-]*)[ ]*:(?=\s|$)")

# 追加到现场文件末尾时的分隔说明（只出现一次，现场可自行删改）
_BANNER = "# ── 以下配置键由升级脚本自动补齐（包内有、现场缺；只增不改，可手动编辑）──"


def _read_text(path: Path) -> str:
    """utf-8-sig：兼容现场用 Windows 编辑器改过、带 BOM 的文件。

    不带它时 BOM 会粘在首行键名上 ⟹ 首个键被当成「缺失」再补一份，config.yaml 出现重复键
    （后写的覆盖前面的，等于悄悄改了现场值）。
    """
    return path.read_text(encoding="utf-8-sig") if path.is_file() else ""


# ────────────────────────── 扁平模式（config.yaml） ──────────────────────────

def _existing_keys(text: str) -> set[str]:
    return {m.group(1) for m in (_KEY_RE.match(line) for line in text.splitlines()) if m}


def _blocks(text: str) -> dict[str, str]:
    """按顶层键切块：{key: 注释块 + 键行 + 其缩进续行}（保持包内原样，含注释）"""
    lines = text.splitlines()
    key_rows = [i for i, line in enumerate(lines) if _KEY_RE.match(line)]
    blocks: dict[str, str] = {}
    for i in key_rows:
        key = _KEY_RE.match(lines[i]).group(1)
        start = i
        # 紧贴键行上方、无空行间隔的连续注释，算这个键的说明
        while start > 0 and lines[start - 1].lstrip().startswith("#"):
            start -= 1
        end = i + 1
        # 缩进续行（嵌套映射 / 列表）
        while end < len(lines) and lines[end].startswith((" ", "\t")):
            end += 1
        blocks.setdefault(key, "\n".join(lines[start:end]).rstrip())
    return blocks


def sync_missing_keys(package_config: Path, target: Path, dry_run: bool = False) -> list[str]:
    """补齐缺失的顶层键，返回补上的键名（按包内出现顺序）；dry_run 时不写盘

    config.yaml 目前是扁平结构。将来若出现「已有顶层键下新增子键」，本模式补不到，
    把调用改成 --nested 即可（嵌套模式对扁平文件同样适用）。
    """
    package_text = _read_text(package_config)
    target_text = _read_text(target)
    blocks = _blocks(package_text)
    present = _existing_keys(target_text)
    missing = [key for key in blocks if key not in present]
    if not missing or dry_run:
        return missing

    body = "\n\n".join(blocks[key] for key in missing)
    new_text = target_text if target_text.endswith("\n") or not target_text else target_text + "\n"
    new_text += f"\n{_BANNER}\n{body}\n"
    _atomic_write(target, new_text)
    return missing


# ────────────────────────── 嵌套模式（lightning.yaml） ──────────────────────────

def _indent(line: str) -> int:
    return len(line) - len(line.lstrip(" "))


def _entries(lines: list[str]) -> list[tuple[int, str, tuple[str, ...], int]]:
    """[(缩进, key, path, 行号)]，按行序；path 是缩进层级推出的键路径"""
    entries: list[tuple[int, str, tuple[str, ...], int]] = []
    stack: list[tuple[int, str]] = []
    for i, line in enumerate(lines):
        match = _ENTRY_RE.match(line)
        if not match:
            continue
        indent = len(match.group("indent"))
        while stack and stack[-1][0] >= indent:
            stack.pop()
        path = tuple(key for _, key in stack) + (match.group("key"),)
        entries.append((indent, match.group("key"), path, i))
        stack.append((indent, match.group("key")))
    return entries


def _has_path(entries: list[tuple[int, str, tuple[str, ...], int]], path: tuple[str, ...]) -> bool:
    return not path or any(entry[2] == path for entry in entries)


def _block_end(lines: list[str], entries, pos: int) -> int:
    """该键的块结束行（不含）：下一个缩进 <= 本键的行之前，再回退掉尾部空行与同级注释"""
    indent, _key, _path, row = entries[pos]
    end = len(lines)
    for indent2, _k2, _p2, row2 in entries[pos + 1:]:
        if indent2 <= indent:
            end = row2
            break
    while end - 1 > row:
        line = lines[end - 1]
        stripped = line.strip()
        same_level_comment = stripped.startswith("#") and _indent(line) <= indent
        if not stripped or same_level_comment:
            end -= 1
        else:
            break
    return end


def _entry_lines(lines: list[str], entries, pos: int) -> list[str]:
    """该键的原文（含紧贴其上的注释行），用于原样搬到现场文件"""
    indent, _key, _path, row = entries[pos]
    start = row
    while start > 0:
        prev = lines[start - 1]
        if prev.strip().startswith("#") and _indent(prev) >= indent:
            start -= 1
        else:
            break
    return lines[start:_block_end(lines, entries, pos)]


def merge_nested(package_config: Path, target: Path, dry_run: bool = False) -> list[str]:
    """按缩进层级补缺失键，返回补上的键路径（a.b 形式）；祖先缺失时整块插入"""
    package_lines = _read_text(package_config).splitlines()
    lines = _read_text(target).splitlines()
    package_entries = _entries(package_lines)

    added: list[str] = []
    prev_top: tuple[str, ...] | None = None  # 包内上一个顶层段，用来就近插入新段
    for pos, (_indent_v, _key, path, _row) in enumerate(package_entries):
        entries = _entries(lines)
        if _has_path(entries, path):
            if len(path) == 1:
                prev_top = path
            continue
        parent = path[:-1]
        if parent and not _has_path(entries, parent):
            continue  # 祖先缺失：由祖先整块插入时一并带过去（祖先在包内更靠前）
        block = _entry_lines(package_lines, package_entries, pos)
        if not block:
            continue
        if parent:
            parent_pos = next(i for i, e in enumerate(entries) if e[2] == parent)
            insert_at = _block_end(lines, entries, parent_pos)
        else:
            # 新段：紧跟在包内上一个顶层段后面（该段现场也有的话），否则追加到文件末尾
            prev_pos = next((i for i, e in enumerate(entries) if e[2] == prev_top), None)
            insert_at = _block_end(lines, entries, prev_pos) if prev_pos is not None else len(lines)
            if insert_at > 0 and lines[insert_at - 1].strip():
                block = [""] + block
        lines[insert_at:insert_at] = block
        if len(path) == 1:
            prev_top = path
        added.append(".".join(path))

    if added and not dry_run:
        new_text = "\n".join(lines) + "\n"
        # 自检：补完全部键后，模板里的每条路径都能解析出来（只插入不改写，原值不会丢）
        new_entries = _entries(lines)
        missing = [p for p in (e[2] for e in package_entries) if not _has_path(new_entries, p)]
        if missing:
            raise RuntimeError(f"补键后自检失败，未写盘: {', '.join('.'.join(p) for p in missing[:5])}")
        _atomic_write(target, new_text)
    return added


# ────────────────────────── json 模式（livox 雷达配置） ──────────────────────────

def merge_json(package_config: Path, target: Path, dry_run: bool = False) -> list[str]:
    """递归补对象里缺失的键，返回补上的键路径（a.b 形式）；现场已有值一律不动

    - 只合并 **对象**：列表（如 livox 的 `lidar_configs` / `host_net_info`）是每台车一份的
      标定数组，按索引合并语义不成立，整段跳过 —— 数组里的新字段需要现场重新保存参数；
    - 新增键的值整个取自模板（对象/标量都行）；
    - 现场文件解析失败 → RuntimeError（调用方告警，不写盘、不阻断升级）。
    """
    def _load(path: Path) -> object:
        text = _read_text(path)
        if not text.strip():
            return {}
        try:
            return json.loads(text)
        except json.JSONDecodeError as exc:
            raise RuntimeError(f"JSON 解析失败: {path}: {exc}") from exc

    package = _load(package_config)
    data = _load(target)

    added: list[str] = []

    def _fill(tpl: object, dst: object, path: tuple[str, ...]) -> None:
        if not isinstance(tpl, dict) or not isinstance(dst, dict):
            return
        for key, value in tpl.items():
            child = path + (key,)
            if key not in dst:
                dst[key] = copy.deepcopy(value)
                added.append(".".join(child))
            else:
                _fill(value, dst[key], child)

    _fill(package, data, ())
    if added and not dry_run:
        _atomic_write(target, json.dumps(data, ensure_ascii=False, indent=2) + "\n")
    return added


# ────────────────────────── env 模式（/etc/robot-controller/env） ──────────────────────────

_ENV_RE = re.compile(r"^(?P<key>[A-Za-z_][A-Za-z0-9_]*)=")
_NO_FILL_MARK = "@no-fill"


def _env_template_lines(lines: list[str]) -> dict[str, str]:
    """{KEY: 模板原文行}；紧邻键上方注释里带 @no-fill 的键不参与补齐"""
    entries: dict[str, str] = {}
    comments: list[str] = []
    for line in lines:
        stripped = line.strip()
        if not stripped:
            comments = []
            continue
        if stripped.startswith("#"):
            comments.append(stripped)
            continue
        match = _ENV_RE.match(line)
        if match and not any(_NO_FILL_MARK in c for c in comments):
            entries.setdefault(match.group("key"), line.rstrip())
        comments = []
    return entries


def sync_env_keys(package_config: Path, target: Path, dry_run: bool = False) -> list[str]:
    """补齐 env 里缺失的 KEY=VALUE，返回补上的键名；dry_run 时不写盘"""
    template = _env_template_lines(_read_text(package_config).splitlines())
    target_text = _read_text(target)
    present = {
        match.group("key")
        for line in target_text.splitlines()
        if (match := _ENV_RE.match(line))
    }
    missing = [key for key in template if key not in present]
    if not missing or dry_run:
        return missing

    new_text = target_text if target_text.endswith("\n") or not target_text else target_text + "\n"
    banner = "# ── 以下环境变量由升级脚本自动补齐（模板新增、现场缺；只增不改）──"
    new_text += f"\n{banner}\n" + "\n".join(template[key] for key in missing) + "\n"
    _atomic_write(target, new_text)
    return missing


# ────────────────────────── ini 模式（systemd unit） ──────────────────────────

_INI_SECTION_RE = re.compile(r"^\[(?P<name>[^\]]+)\]\s*$")
_INI_KEY_RE = re.compile(r"^(?P<key>[A-Za-z_][\w.\-]*)\s*=")


def _ini_sections(lines: list[str]) -> list[tuple[str, list[tuple[str, list[str]]]]]:
    """[(段名, [(键, 原文行[含注释])])]，按模板顺序"""
    sections: list[tuple[str, list[tuple[str, list[str]]]]] = []
    current: list[tuple[str, list[str]]] | None = None
    comments: list[str] = []
    for line in lines:
        section = _INI_SECTION_RE.match(line)
        if section:
            current = []
            sections.append((section.group("name"), current))
            comments = []
            continue
        stripped = line.strip()
        if stripped.startswith("#") or stripped.startswith(";"):
            comments.append(line.rstrip())
            continue
        if not stripped:
            comments = []
            continue
        key = _INI_KEY_RE.match(line)
        if key and current is not None:
            current.append((key.group("key"), comments + [line.rstrip()]))
        comments = []
    return sections


def merge_ini(package_config: Path, target: Path, dry_run: bool = False,
              substitutes: list[str] | None = None) -> list[str]:
    """按 [段]/键 两级补齐，返回补上的键（段.键 / 段名）；dry_run 时不写盘"""
    package_lines = _read_text(package_config).splitlines()
    # newline="" 关闭通用换行翻译，才能看出目标文件原本是 CRLF 还是 LF（写回时沿用）
    target_text = ""
    if target.is_file():
        with target.open("r", encoding="utf-8-sig", newline="") as fh:
            target_text = fh.read()
    eol = "\r\n" if "\r\n" in target_text else "\n"
    lines = target_text.splitlines()
    subs = []
    for item in substitutes or []:
        old, _, new = item.partition("=")
        if old:
            subs.append((old, new))

    def _sub(raw: list[str]) -> list[str]:
        for old, new in subs:
            raw = [line.replace(old, new) for line in raw]
        return raw

    added: list[str] = []
    for name, keys in _ini_sections(package_lines):
        # 定位现场同名段：段头行号 + 段内最后一个 Key= 行号
        header_at = next(
            (i for i, line in enumerate(lines)
             if (match := _INI_SECTION_RE.match(line)) and match.group("name") == name),
            None,
        )
        if header_at is None:
            block = [f"[{name}]"] + [line for _key, raw in keys for line in raw]
            if lines and lines[-1].strip():
                block = [""] + block
            lines.extend(block)
            added.append(name)
            continue

        next_at = next((i for i in range(header_at + 1, len(lines))
                        if _INI_SECTION_RE.match(lines[i])), len(lines))
        section_body = lines[header_at + 1:next_at]
        present = {
            match.group("key")
            for line in section_body
            if (match := _INI_KEY_RE.match(line))
        }
        missing = [(key, raw) for key, raw in keys if key not in present]
        if not missing:
            continue
        # 插在段内最后一个 Key= 之后；段内一个键都没有则紧跟段头
        last_key = header_at
        for offset, line in enumerate(section_body):
            if _INI_KEY_RE.match(line):
                last_key = header_at + 1 + offset
        block = [line for _key, raw in missing for line in _sub(raw)]
        lines[last_key + 1:last_key + 1] = block
        added.extend(f"{name}.{key}" for key, _raw in missing)

    if added and not dry_run:
        _atomic_write(target, eol.join(lines) + eol)
    return added


# ────────────────────────────── 公共 ──────────────────────────────

def _atomic_write(path: Path, text: str) -> None:
    """同目录 .tmp → fsync → os.replace（与项目其它落盘口径一致）"""
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(dir=str(path.parent), prefix=f".{path.name}.", suffix=".tmp")
    try:
        with os.fdopen(fd, "w", encoding="utf-8", newline="\n") as f:
            f.write(text)
            f.flush()
            os.fsync(f.fileno())
        os.chmod(tmp, 0o644)
        os.replace(tmp, path)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="把包内配置的新增键补进现场配置（只增不改、幂等）")
    parser.add_argument("--package-config", required=True, help="包内模板（默认值真源）")
    parser.add_argument("--target", required=True, help="现场配置（已有的值不动）")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--nested", action="store_true", help="YAML 按缩进层级补（lightning.yaml）")
    mode.add_argument("--json", action="store_true", help="JSON 按对象递归补（livox 雷达配置）")
    mode.add_argument("--env", action="store_true", help="KEY=VALUE 逐行补（/etc/robot-controller/env）")
    mode.add_argument("--ini", action="store_true", help="[段]/Key 两级补（systemd unit）")
    parser.add_argument("--substitute", action="append", default=[],
                        metavar="旧=新", help="ini 模式：插入行的字符串替换（可重复）")
    parser.add_argument("--dry-run", action="store_true", help="只列出将补的键，不写盘")
    args = parser.parse_args(argv)

    package_config = Path(args.package_config)
    target = Path(args.target)
    if not package_config.is_file():
        print(f"[SKIP] 包内模板不存在: {package_config}", file=sys.stderr)
        return 0

    try:
        if args.nested:
            added = merge_nested(package_config, target, args.dry_run)
        elif args.json:
            added = merge_json(package_config, target, args.dry_run)
        elif args.env:
            added = sync_env_keys(package_config, target, args.dry_run)
        elif args.ini:
            added = merge_ini(package_config, target, args.dry_run, args.substitute)
        else:
            added = sync_missing_keys(package_config, target, args.dry_run)
    except (OSError, RuntimeError) as exc:
        print(f"[ERROR] 补键失败: {exc}", file=sys.stderr)
        return 1

    if not added:
        print("[OK] 现场配置已含包内全部键")
        return 0
    print(f"[OK] {'将补' if args.dry_run else '已补'} {len(added)} 个键: {', '.join(added)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
