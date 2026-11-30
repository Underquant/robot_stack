from __future__ import annotations

import os
import sys
from pathlib import Path

PROJECT = Path(__file__).resolve().parents[1]
COMMON = PROJECT.parents[1] / "Common" / "python"
os.environ["ROBOT_PLATFORM_HTTP_HOST"] = ""
os.environ["ROBOT_UPGRADE_API_URL"] = ""
for path in (PROJECT, PROJECT / "sbRosPackage" / "robot_actions", COMMON):
    value = str(path)
    if value not in sys.path:
        sys.path.insert(0, value)

from sbkit.common import set_project_root

set_project_root(str(PROJECT))
