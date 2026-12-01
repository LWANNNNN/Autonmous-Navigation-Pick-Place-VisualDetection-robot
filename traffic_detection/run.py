#!/usr/bin/env python3
"""最外层启动脚本。

用法（在任意目录都可以）：
    python3 run.py
    python3 run.py --preset strict
    python3 run.py --self-test --image test.jpg
"""

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from traffic_detection.cli import main  # noqa: E402

if __name__ == "__main__":
    raise SystemExit(main())
