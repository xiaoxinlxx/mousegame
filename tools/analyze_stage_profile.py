# -*- coding: utf-8 -*-
"""把会话日志里的逐阶段耗时（`motion.stage_ms`）汇总成一张表。

前置：跑服务前设置 `LIE_TRACK_PROFILE=1`，跟踪器会为每帧记录
`guard / pre / yolo / reg / assoc / total`（单位 ms，见 `tracker/yolo_tracker.py`）。
本脚本回答两个问题：
    1) 47 ms 的 infer 到底落在哪一段（yolo？相位配准？还是栈外）；
    2) 早退帧（关窗/闪白/重复帧）占多少，是否值得单独处理。

`栈外 = capture_to_result - total`：包含状态机开销、线程调度等待、
以及采集线程到算法线程之间的排队。它大，说明问题不在跟踪器里。

用法：
    python tools/analyze_stage_profile.py outputs/sessions/xxx.jsonl
"""

from __future__ import annotations

import argparse
import json
import statistics as st
from pathlib import Path

STAGES = ["guard", "pre", "yolo", "reg", "assoc"]


def pct(values, q):
    if not values:
        return float("nan")
    ordered = sorted(values)
    return ordered[min(len(ordered) - 1, int(len(ordered) * q))]


def main() -> None:
    parser = argparse.ArgumentParser(description="逐阶段耗时汇总")
    parser.add_argument("file", help="会话 JSONL")
    args = parser.parse_args()

    path = Path(args.file)
    rows = []
    with path.open(encoding="utf-8") as fh:
        fh.readline()  # 头
        for line in fh:
            try:
                frame = json.loads(line)
            except json.JSONDecodeError:
                continue
            motion = frame.get("motion") or {}
            stage = motion.get("stage_ms")
            if not stage:
                continue
            rows.append((motion.get("infer_ms"), motion.get("capture_to_result_ms"), stage))

    if not rows:
        raise SystemExit("这份日志里没有 stage_ms：请用 LIE_TRACK_PROFILE=1 重启服务后再打一局。")

    full = [r for r in rows if r[2].get("yolo") is not None]
    early = [r for r in rows if r[2].get("yolo") is None]
    print(f"帧数 {len(rows)}：完整路径 {len(full)}（{100.0 * len(full) / len(rows):.1f}%），"
          f"早退 {len(early)}（{100.0 * len(early) / len(rows):.1f}%）")

    infer = [r[0] for r in rows if r[0] is not None]
    c2r = [r[1] for r in rows if r[1] is not None]
    print(f"infer_ms      n={len(infer)} mean={st.mean(infer):6.2f} p50={pct(infer, .5):6.2f} p90={pct(infer, .9):6.2f}")
    print(f"c2r_ms        n={len(c2r)} mean={st.mean(c2r):6.2f} p50={pct(c2r, .5):6.2f} p90={pct(c2r, .9):6.2f}")

    print("\n== 完整路径的逐阶段（ms）")
    print(f"{'阶段':>6} {'mean':>7} {'p50':>7} {'p90':>7} {'占比':>7}")
    total_mean = st.mean([r[2]["total"] for r in full])
    for key in STAGES:
        vals = [r[2][key] for r in full if r[2].get(key) is not None]
        if not vals:
            continue
        mean = st.mean(vals)
        print(f"{key:>6} {mean:>7.2f} {pct(vals, .5):>7.2f} {pct(vals, .9):>7.2f}"
              f" {100.0 * mean / max(1e-9, total_mean):>6.1f}%")
    print(f"{'total':>6} {total_mean:>7.2f}")

    # 本线程 CPU 时间（TSC 周期）：wall - cpu = 不在本线程账上的时间，
    # 包括等 GIL、抢不到核、以及 torch/cv2 用自己的 worker 线程替我们干活。
    # 因此整帧的 wait 只能横向比（同配置不同时段），而 assoc 段是纯 Python + 小 numpy，
    # 它的 wall - cpu 才是干净的「纯等待」（D-025）。
    waits = [r[2]["wait"] for r in full if r[2].get("wait") is not None]
    cpus = [r[2]["cpu"] for r in full if r[2].get("cpu") is not None]
    if waits:
        share = 100.0 * st.mean(waits) / max(1e-9, total_mean)
        print(f"\n== 等待 vs 计算（本线程 CPU 时间，TSC 周期）")
        print(f"cpu  mean {st.mean(cpus):6.2f}  p50 {pct(cpus, .5):6.2f}  p90 {pct(cpus, .9):6.2f}")
        print(f"wait mean {st.mean(waits):6.2f}  p50 {pct(waits, .5):6.2f}  p90 {pct(waits, .9):6.2f}"
              f"  = total 的 {share:.1f}%")
        print("  整帧 wait 含 torch/cv2 并行 worker 的时间，只适合同配置横向比；"
              "assoc 段没有并行工作，下面两行才是纯等待。")
        assoc = [r[2]["assoc"] for r in full if r[2].get("assoc") is not None]
        assoc_cpu = [r[2]["assoc_cpu"] for r in full if r[2].get("assoc_cpu") is not None]
        if assoc_cpu:
            gap = st.mean(assoc) - st.mean(assoc_cpu)
            share = gap / max(1e-9, st.mean(assoc))
            print(f"assoc wall mean {st.mean(assoc):6.2f}  其中 cpu {st.mean(assoc_cpu):6.2f}"
                  f"  → 等待 {gap:6.2f}（{share * 100:.0f}%）")
            # 这句必须跟着数据走：D-036 的旧版把它写成了固定文案，
            # 于是「assoc 是算不是等」的局也被打印成「该削争用方」，误导了一次排查。
            if share >= 0.5:
                print("  assoc 一半以上的时间不在本线程账上 → 该段是「等」不是「算」；"
                      "要削的是同进程里的争用方（预览编码/HTTP 轮询/采集），不是关联代码。")
            elif share <= 0.2:
                print("  assoc 的时间几乎都记在本线程 CPU 上 → 该段是「算」不是「等」；"
                      "削争用方没用，只能削匹配本身（框数/候选数/距离矩阵）。")
            else:
                print("  assoc 的等待占比居中，算与等各占一半，两边都要看。")

    # 栈外开销：infer 与 tracker 内部计时之差
    outer = [r[0] - r[2]["total"] for r in full if r[0] is not None]
    if outer:
        print(f"\n栈外（infer - total）= mean {st.mean(outer):.2f}  p50 {pct(outer, .5):.2f}"
              f"  p90 {pct(outer, .9):.2f} ms")
        print("  栈外大 → 状态机/线程排队/采集等待；栈外小 → 时间确实花在跟踪器里。")

    print("\n== 早退帧构成")
    print(f"{'total':>7} mean={st.mean([r[2]['total'] for r in early]):.2f} ms"
          if early else "  无")

    if len(early) < len(rows):
        theoretical = 1000.0 / total_mean
        print(f"\n仅按跟踪器内部耗时算，帧率上限 {theoretical:.1f} fps"
              f"（实测 c2r p50 {pct(c2r, .5):.1f} ms → {1000.0 / max(1e-9, pct(c2r, .5)):.1f} fps）")


if __name__ == "__main__":
    main()
