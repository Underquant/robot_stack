#!/bin/bash
# One-time compatibility installer for the pre-Common v2.2.29 installation.
set -e

ROOT=/opt/robot-controller
STAMP=$(date +%Y%m%d_%H%M%S)

cp "$ROOT/main.py" "$ROOT/main.py.before-camera-$STAMP"
python3 - "$ROOT/main.py" <<'PY'
from pathlib import Path
import sys

path = Path(sys.argv[1])
text = path.read_text(encoding="utf-8")
if "camera_remote" not in text:
    marker = "    from app.routes import api  # noqa: F401 注册路由\n"
    if marker not in text:
        raise SystemExit("main.py route marker not found")
    text = text.replace(
        marker,
        marker
        + "    from camera_remote import router as camera_router\n"
        + "    app.include_router(camera_router)\n",
        1,
    )
    path.write_text(text, encoding="utf-8", newline="\n")
PY

echo linaro | sudo -S systemctl restart robot-controller
for _ in $(seq 1 30); do
    if curl -fsS --max-time 3 http://127.0.0.1:8000/openapi.json 2>/dev/null |
        grep -q '/api/v1/camera/status'; then
        echo "camera_route=ready"
        exit 0
    fi
    sleep 2
done

echo "camera_route=missing"
journalctl -u robot-controller -n 80 --no-pager 2>/dev/null | tail -80
exit 1
