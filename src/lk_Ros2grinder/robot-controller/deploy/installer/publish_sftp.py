#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把 dist/installer/publish/ 上传到 Windows / IIS 静态目录（SFTP）。

为什么不用 publish.sh 的 scp：目标是 Windows OpenSSH，无人值守下 scp 会卡在
交互式密码提示，piped/CI 场景直接失败；paramiko 可以带私钥或密码建 SFTP。

认证二选一，**私钥优先**:
    RC_SFTP_KEY               私钥路径（OpenSSH ed25519 / ecdsa / rsa）
    RC_SFTP_KEY_PASSPHRASE    私钥口令（私钥无口令时不用设）
    RC_SFTP_PASSWORD          密码（服务器没配公钥时的回退）

用法:
    # 免密：公钥已加到服务器账号的 authorized_keys
    set RC_SFTP_KEY=%USERPROFILE%\\.ssh\\id_ed25519
    python deploy/installer/publish_sftp.py \
        --host iot.subei88.com --user Administrator \
        --remote-dir /E:/subei_app/subei_iot_app_z02/wwwroot/Upload/RobotController \
        --local-dir dist/installer/publish

    # 回退：密码走环境变量，避免进 shell 历史 / 进程列表
    set RC_SFTP_PASSWORD=******
    python deploy/installer/publish_sftp.py --host ... --user ... --remote-dir ... \
        --local-dir dist/installer/publish

    python deploy/installer/publish_sftp.py ... --list-only   # 只列远端，不上传

注意: Windows OpenSSH 的 SFTP 用盘符前缀路径，形如 /E:/dir/sub（本脚本按此传参）。
"""
import argparse
import hashlib
import io
import os
import sys
import tarfile

# 「当前版本指针」文件名（publish.sh 生成、bootstrap.sh 读取）：必须最后上传，
# 见 main() 里的上传顺序说明。两处名字必须一致，故抽成常量。
_LATEST_NAME = "latest.txt"

# 自解压标记：.run/.bin 的引导头与载荷分界（build.py 写、installer_header.sh 读）
_PAYLOAD_MARKER = b"__PAYLOAD_BELOW__\n"

# 服务器拆包（默认）：OTA 三件不在本地上传，只在服务器上跑一次的拆包脚本。
# 为什么放服务器跑：.bin 里内嵌的 payload.tar.gz 才是 OTA 载荷（同一份字节），
# 本地再传一遍 40MB 属于重复上传；服务器拆包只花几秒、不占带宽。
#
# 为什么不用 tar.exe：这台服务器是 Windows Server 2016，tar.exe 能起来但一解包就
# `Cannot fork: Function not implemented`（SSH 会话里 fork 不可用），服务器也没有
# python/7z/unzip。所以这里用 .NET 的 GZipStream 解压，再自己按 512 字节块走 tar
# 头（名字 0..100、八进制大小 124..136），只落需要的三个成员 —— 无外部依赖。
# 落盘时加 UTF-8 BOM：PS 5.1 只有在有 BOM 时才按 UTF-8 读脚本，否则中文注释会被
# 当成 ANSI 而解析错乱。
_DERIVE_PS1 = r"""
param(
  [Parameter(Mandatory=$true)][string]$Bin,
  [Parameter(Mandatory=$true)][string]$OutDir,
  [Parameter(Mandatory=$true)][string]$Ver
)
$ErrorActionPreference = 'Stop'
Add-Type -AssemblyName System.IO.Compression | Out-Null
$marker = "__PAYLOAD_BELOW__`n"

# 1) 在引导头里定位载荷起点
$buf = New-Object byte[] 65536
$fs = [IO.File]::OpenRead($Bin)
try { $n = $fs.Read($buf, 0, $buf.Length) } finally { $fs.Close() }
$head = [Text.Encoding]::GetEncoding(28591).GetString($buf, 0, $n)
$idx = $head.IndexOf($marker)
if ($idx -lt 0) { Write-Error "payload marker not found in $Bin"; exit 2 }
$offset = $idx + $marker.Length

function Skip-Bytes($stream, [int64]$count) {
  $tmp = New-Object byte[] 65536
  while ($count -gt 0) {
    $want = [int][Math]::Min([int64]$tmp.Length, $count)
    $got = $stream.Read($tmp, 0, $want)
    if ($got -le 0) { throw "unexpected EOF" }
    $count -= $got
  }
}

$name_ota = "robot-controller-v$Ver.tar.gz"
$wanted = @($name_ota, ($name_ota + ".sha256"), ($name_ota + ".sig"))
$stage = Join-Path $env:TEMP ("rc-ota-" + [guid]::NewGuid().ToString("N"))
New-Item -ItemType Directory -Path $stage -Force | Out-Null

try {
  # 2) 从载荷起点流式解压，按 tar 结构走块
  $fs = [IO.File]::OpenRead($Bin)
  [void]$fs.Seek($offset, 'Begin')
  $gz = New-Object System.IO.Compression.GZipStream($fs, [System.IO.Compression.CompressionMode]::Decompress)
  try {
    $hdr = New-Object byte[] 512
    while ($true) {
      $read = 0
      while ($read -lt 512) {
        $got = $gz.Read($hdr, $read, 512 - $read)
        if ($got -le 0) { break }
        $read += $got
      }
      if ($read -lt 512) { break }
      if ($hdr[0] -eq 0) { break }   # 全零块 = 归档结束

      $name = ([Text.Encoding]::ASCII.GetString($hdr, 0, 100)).Trim([char]0, [char]' ', [char]'.', [char]'/')
      $sizeRaw = ([Text.Encoding]::ASCII.GetString($hdr, 124, 12)).Trim([char]0, [char]' ')
      $size = 0
      if ($sizeRaw) { $size = [Convert]::ToInt64($sizeRaw, 8) }
      $type = [char]$hdr[156]

      if (($type -eq '0' -or $type -eq [char]0) -and ($wanted -contains $name)) {
        $target = Join-Path $stage $name
        $out = [IO.File]::Create($target)
        try {
          $left = $size
          $chunk = New-Object byte[] 65536
          while ($left -gt 0) {
            $want = [int][Math]::Min([int64]$chunk.Length, $left)
            $got = $gz.Read($chunk, 0, $want)
            if ($got -le 0) { throw "unexpected EOF in $name" }
            $out.Write($chunk, 0, $got)
            $left -= $got
          }
        } finally { $out.Close() }
      } else {
        Skip-Bytes $gz $size
      }
      $pad = (512 - ($size % 512)) % 512
      if ($pad -gt 0) { Skip-Bytes $gz $pad }
    }
  } finally { $gz.Close(); $fs.Close() }

  # 3) 改名落到发布目录（校验/签名带 .txt：IIS 只认已映射的扩展名）
  $ota = Join-Path $stage $name_ota
  if (-not (Test-Path $ota)) { Write-Error "missing $name_ota in payload"; exit 4 }
  $target = Join-Path $OutDir $name_ota
  Copy-Item -Force $ota $target
  Copy-Item -Force ($ota + ".sha256") (Join-Path $OutDir ($name_ota + ".sha256.txt"))
  Copy-Item -Force ($ota + ".sig") (Join-Path $OutDir ($name_ota + ".sig.txt"))

  # 4) 复核：落盘的 sha256 必须与包内清单一致
  $sha = (Get-FileHash -Algorithm SHA256 -Path $target).Hash.ToLower()
  $declared = (((Get-Content -Raw (Join-Path $OutDir ($name_ota + ".sha256.txt"))) -split '\s+')[0]).ToLower()
  if ($sha -ne $declared) { Write-Error "sha mismatch: $sha vs $declared"; exit 5 }
  Write-Output ("OK " + $sha + " " + (Get-Item $target).Length)
}
finally {
  Remove-Item -Recurse -Force $stage -ErrorAction SilentlyContinue
}
"""


def log(msg):
    print(msg, flush=True)


def _exists(sftp, path):
    try:
        sftp.stat(path)
        return True
    except IOError:
        return False


def ensure_dir(sftp, path):
    """逐级创建目录（paramiko 的 mkdir 不递归）。"""
    parts = [p for p in path.replace("\\", "/").split("/") if p]
    cur = ""
    for p in parts:
        cur = f"{cur}/{p}"
        if not _exists(sftp, cur):
            log(f"[INFO]    创建目录 {cur}")
            sftp.mkdir(cur)
    return cur


def _load_private_key(paramiko, path, passphrase):
    """按 ed25519 → ecdsa → rsa 顺序试解析私钥（paramiko 需按类型显式加载）。"""
    path = os.path.expanduser(path)
    if not os.path.isfile(path):
        raise FileNotFoundError(f"私钥不存在: {path}")
    for cls in (paramiko.Ed25519Key, paramiko.ECDSAKey, paramiko.RSAKey):
        try:
            return cls.from_private_key_file(path, password=passphrase)
        except paramiko.PasswordRequiredException:
            # 私钥有口令但没给 —— 换类型重试也没用，直接往上抛
            raise
        except Exception:
            continue
    raise ValueError(f"无法识别的私钥格式: {path}（支持 OpenSSH ed25519 / ecdsa / rsa）")


def _expected_ota_from_bin(bin_path):
    """从本地 .bin 里取出内嵌的 OTA tar.gz，返回 (sha256, size)。

    服务器拆包的结果必须与这里逐字节对上 —— 错位、漏字节、拆到旧包都会当场露馅。
    """
    with open(bin_path, "rb") as fh:
        data = fh.read()
    idx = data.find(_PAYLOAD_MARKER)
    if idx < 0:
        raise ValueError(f"{os.path.basename(bin_path)} 里找不到自解压标记")
    payload = data[idx + len(_PAYLOAD_MARKER):]
    with tarfile.open(fileobj=io.BytesIO(payload), mode="r:gz") as outer:
        inner = next((n for n in outer.getnames() if n.endswith(".tar.gz")), "")
        if not inner:
            raise ValueError("载荷里没有 tar.gz")
        blob = outer.extractfile(inner).read()
    return hashlib.sha256(blob).hexdigest(), len(blob)


def _derive_ota_on_server(cli, sftp, remote_dir, version, local_dir):
    """在服务器上把 .bin 拆成 OTA 三件（省掉一次 40MB 上传）。

    服务器是 Windows + OpenSSH：脚本走 SFTP 落到 C:\\Windows\\Temp，本地不留痕；
    跑完删除。返回值 0 = 成功。
    """
    ota_name = f"robot-controller-v{version}.tar.gz"
    bin_name = f"robot-controller-installer-v{version}.bin"
    expected_sha, expected_size = _expected_ota_from_bin(os.path.join(local_dir, bin_name))

    win_dir = remote_dir.strip("/").replace("/", "\\")
    win_bin = f"{win_dir}\\{bin_name}"
    script_win = f"C:\\Windows\\Temp\\rc_derive_ota_{os.getpid()}.ps1"
    script_sftp = "/" + script_win.replace("\\", "/")

    log("[INFO]    服务器侧拆包：从 .bin 取出 OTA 三件（不重复上传 40MB）...")
    try:
        # BOM + UTF-8：PS 5.1 只有见到 BOM 才按 UTF-8 解析脚本
        sftp.putfo(io.BytesIO(b"\xef\xbb\xbf" + _DERIVE_PS1.encode("utf-8")), script_sftp)
    except IOError as e:
        log(f"[ERROR]   无法写入服务器临时脚本: {e}")
        return 6

    cmd = (f'powershell -NoProfile -ExecutionPolicy Bypass -File "{script_win}" '
           f'-Bin "{win_bin}" -OutDir "{win_dir}" -Ver "{version}"')
    try:
        _in, out, err = cli.exec_command(cmd, timeout=300)
        stdout = out.read().decode("utf-8", "replace")
        stderr = err.read().decode("utf-8", "replace")
        rc = out.channel.recv_exit_status()
    finally:
        try:
            sftp.remove(script_sftp)
        except IOError:
            pass

    line = next((l for l in stdout.splitlines() if l.startswith("OK ")), "")
    if rc != 0 or not line:
        detail = (stderr or stdout).strip()[:300]
        log(f"[ERROR]   服务器拆包失败 rc={rc}: {detail}")
        return 6
    parts = line.split()
    got_sha, got_size = parts[1], int(parts[2])
    if got_sha != expected_sha or got_size != expected_size:
        log(f"[ERROR]   拆出来的 OTA 与本地 .bin 内嵌的不一致"
            f"（sha {got_sha[:16]}… / 期望 {expected_sha[:16]}…，"
            f"{got_size} / {expected_size} B）")
        return 6
    log(f"[SUCCESS] 服务器已生成 {ota_name}"
        f"（{got_size / 1048576:.1f} MB，sha256 与本地 .bin 内嵌逐字节一致）")
    return 0


def main():
    ap = argparse.ArgumentParser(description="上传一键安装包到 Windows/IIS 静态目录（SFTP）")
    ap.add_argument("--host", required=True)
    ap.add_argument("--port", type=int, default=22)
    ap.add_argument("--user", required=True)
    ap.add_argument("--key", default=os.environ.get("RC_SFTP_KEY", ""),
                    help="私钥路径（默认读环境变量 RC_SFTP_KEY）；给了就不再要求密码")
    ap.add_argument("--key-passphrase", default=os.environ.get("RC_SFTP_KEY_PASSPHRASE", ""),
                    help="私钥口令（默认读环境变量 RC_SFTP_KEY_PASSPHRASE）")
    ap.add_argument("--password", default=os.environ.get("RC_SFTP_PASSWORD", ""),
                    help="密码（默认读环境变量 RC_SFTP_PASSWORD）；没配公钥时才用")
    ap.add_argument("--remote-dir", required=True, help="远端目标目录，如 /E:/.../Upload/RobotController")
    ap.add_argument("--local-dir", default=os.path.join("dist", "installer", "publish"))
    ap.add_argument("--list-only", action="store_true", help="只列远端目录，不上传")
    ap.add_argument("--upload-ota", action="store_true",
                    help="OTA 三件直接上传（默认改为服务器从 .bin 里拆，省一次 40MB 上传）")
    args = ap.parse_args()

    try:
        import paramiko
    except ImportError:
        log("[ERROR]   缺少 paramiko：pip install paramiko")
        return 2

    if not args.key and not args.password:
        log("[ERROR]   未提供凭据：设置 RC_SFTP_KEY（私钥路径）或 RC_SFTP_PASSWORD，"
            "也可用 --key / --password")
        return 2

    if args.key:
        try:
            pkey = _load_private_key(paramiko, args.key, args.key_passphrase)
        except paramiko.PasswordRequiredException:
            log("[ERROR]   私钥有口令：用 --key-passphrase 或环境变量 RC_SFTP_KEY_PASSPHRASE")
            return 2
        except Exception as e:
            log(f"[ERROR]   加载私钥失败: {type(e).__name__}: {e}")
            return 2
        # 显式给了私钥就不再让 paramiko 去试其它 key / agent，认证路径确定
        connect_kwargs = {"pkey": pkey, "look_for_keys": False, "allow_agent": False}
    else:
        connect_kwargs = {"password": args.password}

    local_dir = os.path.abspath(args.local_dir)
    files = []
    if not args.list_only:
        if not os.path.isdir(local_dir):
            log(f"[ERROR]   本地目录不存在: {local_dir}（先跑 publish.sh --dry-run）")
            return 2
        # 上传顺序：latest.txt 是「当前版本指针」，必须**最后**上传。若它先落地，而
        # .bin（30+ MB）还没传完，此刻拉包的车机会拿到「新版本号 + 半截/缺失的包」，
        # sha256 必然失败（不会装错，但会装失败）。载荷与校验文件先落地、指针最后翻，
        # 任何时刻 latest.txt 指向的版本都已在远端完整就位。
        files = sorted(
            (f for f in os.listdir(local_dir)
             if os.path.isfile(os.path.join(local_dir, f))),
            key=lambda n: (n == _LATEST_NAME, n),
        )
        if not files:
            log(f"[ERROR]   本地目录为空: {local_dir}")
            return 2

    # OTA 三件默认不上传：由服务器从 .bin 里拆（同一份字节只走一次网）。
    # --upload-ota 是退路（远端不能执行命令时用），平时不用管。
    derive = not args.upload_ota
    version = ""
    if derive:
        latest_path = os.path.join(local_dir, _LATEST_NAME)
        if not os.path.isfile(latest_path):
            log(f"[ERROR]   服务器拆包需要 {_LATEST_NAME} 来确定版本号")
            return 2
        with open(latest_path, "r", encoding="utf-8") as fh:
            version = fh.read().strip()
        ota_name = f"robot-controller-v{version}.tar.gz"
        derived = {ota_name, ota_name + ".sha256.txt", ota_name + ".sig.txt"}
        files = [f for f in files if f not in derived]
        log(f"[INFO]    OTA 三件不在本地传：由服务器从 .bin 里拆（省 {len(derived)} 个文件 / 约 40MB）")

    log(f"[INFO]    连接 {args.user}@{args.host}:{args.port} ...")
    cli = paramiko.SSHClient()
    cli.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    try:
        cli.connect(args.host, port=args.port, username=args.user,
                    timeout=20, banner_timeout=30, auth_timeout=30, **connect_kwargs)
    except Exception as e:
        log(f"[ERROR]   SSH 连接失败: {type(e).__name__}: {e}")
        return 3

    try:
        sftp = cli.open_sftp()

        if args.list_only:
            log(f"[INFO]    列远端 {args.remote_dir}")
            try:
                for a in sftp.listdir_attr(args.remote_dir):
                    log(f"          {a.st_size:>12}  {a.filename}")
            except IOError as e:
                log(f"[ERROR]   无法列出: {e}")
                return 4
            return 0

        ensure_dir(sftp, args.remote_dir)
        remote_dir = args.remote_dir.rstrip("/")

        def _put(name):
            lp = os.path.join(local_dir, name)
            rp = f"{remote_dir}/{name}"
            size = os.path.getsize(lp)
            log(f"[INFO]    上传 {name} ({size / 1048576:.1f} MB) ...")
            sftp.put(lp, rp)
            got = sftp.stat(rp).st_size
            if got != size:
                log(f"[ERROR]   {name} 大小不符（本地 {size} / 远端 {got}）")
                return 5
            return 0

        # latest.txt 始终最后：要等服务器的 OTA 拆完再翻指针
        head = [f for f in files if f != _LATEST_NAME]
        tail = [f for f in files if f == _LATEST_NAME]
        for name in head:
            rc = _put(name)
            if rc:
                return rc

        if derive:
            rc = _derive_ota_on_server(cli, sftp, remote_dir, version, local_dir)
            if rc:
                return rc

        for name in tail:
            rc = _put(name)
            if rc:
                return rc

        log("[SUCCESS] 上传完成，远端目录:")
        for a in sftp.listdir_attr(remote_dir):
            log(f"          {a.st_size:>12}  {a.filename}")
        return 0
    finally:
        cli.close()


if __name__ == "__main__":
    sys.exit(main())
