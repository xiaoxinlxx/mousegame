# -*- coding: utf-8 -*-
"""实机测试状态记录器：按固定间隔采样 /api/status 写入 JSONL 时间序列。"""

from __future__ import annotations

import argparse
import json
import time
import urllib.request

FIELDS = (
    "state",
    "fps",
    "mouse_active",
    "mouse_interrupted",
    "mouse_target_screen",
    "mouse_motion",
    "detected_box",
    "predicted_center",
    "false_lock",
)


def main() -> None:
    parser = argparse.ArgumentParser(description="采样网页服务状态到 JSONL")
    parser.add_argument("--url", default="http://127.0.0.1:8088/api/status")
    parser.add_argument("--out", required=True)
    parser.add_argument("--interval", type=float, default=0.25)
    parser.add_argument("--duration", type=float, default=7200.0)
    args = parser.parse_args()

    end = time.time() + args.duration
    with open(args.out, "a", encoding="utf-8") as f:
        while time.time() < end:
            try:
                with urllib.request.urlopen(args.url, timeout=3) as r:
                    d = json.load(r)
                rec = {k: d.get(k) for k in FIELDS}
                rec["t"] = round(time.time(), 3)
                rec["processing_fps"] = d.get("performance", {}).get("processing_fps")
            except Exception as e:
                rec = {"t": round(time.time(), 3), "error": str(e)}
            f.write(json.dumps(rec, ensure_ascii=False) + "\n")
            f.flush()
            time.sleep(args.interval)


if __name__ == "__main__":
    main()
