#!/usr/bin/env python3
"""生成 config.yaml 的 `admin_safety_password`（敏感操作二次确认口令）哈希值。

用法：
    python gen_safety_password.py 989898

输出一行 `salt$pbkdf2_hex`，整行替换 config.yaml 里的 admin_safety_password 即可（需重启后端生效）。
App 侧输入明文后先做 md5 再上送，故这里存的是 hash(md5(明文))。

算法与 sbCommon.common.auth.hash_password / verify_password 严格一致（salt=16字节hex，
PBKDF2-HMAC-SHA256，10万次迭代），仅在同一文件里复刻以避免脚本依赖运行环境。
"""

import hashlib
import os
import sys


def hash_password(password: str) -> str:
    salt = os.urandom(16).hex()
    h = hashlib.pbkdf2_hmac("sha256", password.encode("utf-8"), salt.encode("utf-8"), 100000)
    return f"{salt}${h.hex()}"


def main() -> None:
    if len(sys.argv) != 2 or not sys.argv[1]:
        print("用法: python gen_safety_password.py <明文口令>", file=sys.stderr)
        sys.exit(2)
    plain = sys.argv[1]
    md5_value = hashlib.md5(plain.encode("utf-8")).hexdigest()
    print(hash_password(md5_value))


if __name__ == "__main__":
    main()
