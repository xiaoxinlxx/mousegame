"""从真实录屏自动生成「背景对齐 3 通道时序灰度图」单类 YOLO 训练数据集。

输出结构（YOLO detect 标准格式，单类 0: target）：
  <out_dir>/
    dataset.yaml
    images/{train,val}/*.jpg
    labels/{train,val}/*.txt
    summary.json

关键设计：
1. 严格按视频维度切分 train / val（同一段视频绝不跨集），杜绝数据泄漏；
2. 教师信号使用现役 YoloMotionTracker，叠加三重质控门槛（TRACK 高置信 + 双滞后相位配准有效
   + 框内时空色散显著高于盘面中位色散），滤除合框/误锁噪声标签；
3. 自动混合 60 / 30 / 20 FPS 采样步长，使模型天然适应不同采集帧率下的 50ms / 100ms 重影宽度；
4. 附带约 8% 纯灰静止负样本（空标签），压制无运动前景时的误报。
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tracker.state_machine import DetectorState, LieDetectorStateMachine
from tracker.temporal_assembler import TemporalAssembler


def _box_chroma_ratio(temporal_bgr: np.ndarray, box: np.ndarray) -> float:
    """计算框内三通道色散强度与整盘中位色散之比（>2.2 表示框内有真实独立运动）。"""
    h, w = temporal_bgr.shape[:2]
    chroma = (
        np.max(temporal_bgr, axis=2).astype(np.float32)
        - np.min(temporal_bgr, axis=2).astype(np.float32)
    )
    xa = max(0, min(w - 1, int(round(box[0]))))
    ya = max(0, min(h - 1, int(round(box[1]))))
    xb = max(xa + 1, min(w, int(round(box[2]))))
    yb = max(ya + 1, min(h, int(round(box[3]))))
    box_mean = float(chroma[ya:yb, xa:xb].mean())
    bg_med = float(np.median(chroma))
    return box_mean / (bg_med + 1.5)


def _write_sample(
    img_dir: Path,
    lbl_dir: Path,
    stem: str,
    temporal_bgr: np.ndarray,
    box: np.ndarray | None,
) -> None:
    img_path = img_dir / f"{stem}.jpg"
    lbl_path = lbl_dir / f"{stem}.txt"
    ok, buf = cv2.imencode(".jpg", temporal_bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 95])
    if not ok:
        return
    buf.tofile(str(img_path))
    if box is None:
        lbl_path.write_text("", encoding="utf-8")
        return
    h, w = temporal_bgr.shape[:2]
    x1 = float(np.clip(box[0], 0.0, w))
    y1 = float(np.clip(box[1], 0.0, h))
    x2 = float(np.clip(box[2], 0.0, w))
    y2 = float(np.clip(box[3], 0.0, h))
    bw = max(1.0, x2 - x1)
    bh = max(1.0, y2 - y1)
    cx = (x1 + x2) * 0.5 / w
    cy = (y1 + y2) * 0.5 / h
    nw = bw / w
    nh = bh / h
    lbl_path.write_text(f"0 {cx:.6f} {cy:.6f} {nw:.6f} {nh:.6f}\n", encoding="utf-8")


def process_one_video(
    video_path: Path,
    split: str,
    out_dir: Path,
    *,
    video_idx: int,
    step_frames: int = 2,
    save_stride: int = 4,
    min_conf: float = 0.72,
    min_resp: float = 0.32,
    min_chroma_ratio: float = 2.0,
    max_samples_per_video: int = 90,
) -> dict:
    cap = cv2.VideoCapture(str(video_path))
    if not cap.isOpened():
        return {"video": video_path.name, "error": "open_failed", "pos": 0, "neg": 0}
    fps = float(cap.get(cv2.CAP_PROP_FPS) or 60.0)
    sm = LieDetectorStateMachine(enable_dialog_sentinel=True)
    asm = TemporalAssembler(far_lag_ms=100.0, near_lag_ms=50.0, max_reg_width=384)
    img_dir = out_dir / "images" / split
    lbl_dir = out_dir / "labels" / split

    pos = 0
    neg = 0
    skipped_low_chroma = 0
    skipped_merged = 0
    frame_idx = 0
    active_ticks = 0
    was_active = False

    # 混合帧率模拟：覆盖 30 / 20 / 15 FPS（step 2/3/4），贴合实机波动帧率
    eff_step = step_frames if step_frames > 0 else (2, 3, 4, 2)[video_idx % 4]
    rng = np.random.RandomState(1000 + video_idx)

    try:
        while True:
            if pos >= max_samples_per_video and neg >= 4:
                break
            ok, frame = cap.read()
            if not ok:
                break
            if frame_idx % eff_step != 0:
                frame_idx += 1
                continue
            t = frame_idx / fps
            res = sm.update(frame, timestamp=t)
            tracker = sm.tracker

            if res.state != DetectorState.ACTIVE or not tracker.acquired or tracker.dialog_roi is None:
                if was_active:
                    asm.reset()
                    was_active = False
                frame_idx += 1
                continue

            if not was_active:
                asm.reset()
                was_active = True

            x0, y0, w, h = tracker.dialog_roi
            arena = frame[y0:y0 + h, x0:x0 + w]
            if arena.shape[0] != h or arena.shape[1] != w:
                frame_idx += 1
                continue

            if tracker.mode == "FLASH":
                asm.reset()
                frame_idx += 1
                continue

            tf = asm.push_and_assemble(arena, t, compute_residual=False)
            active_ticks += 1

            if active_ticks % save_stride != 0:
                frame_idx += 1
                continue

            # 1) 负样本：纯灰静止石盘（所有静态诱饵重合、零运动前景），压制空盘误报
            if neg < 4 and active_ticks % (save_stride * 4) == 0:
                g = tf.temporal_bgr[:, :, 2]
                static_neg = np.stack([g, g, g], axis=-1)
                _write_sample(img_dir, lbl_dir, f"v{video_idx:03d}_f{frame_idx:05d}_neg", static_neg, None)
                neg += 1

            # 2) 正样本：三重质控门控
            if (
                pos < max_samples_per_video
                and tracker.mode == "TRACK"
                and tf.both_valid
                and tf.far_response >= min_resp
                and tf.near_response >= min_resp
                and tracker._selected is not None
                and tracker.confidence >= min_conf
                and tracker._selected < len(tracker.candidates)
            ):
                cand = tracker.candidates[tracker._selected]
                gx1, gy1, gx2, gy2 = cand["box"]
                box_local = np.array([gx1 - x0, gy1 - y0, gx2 - x0, gy2 - y0], dtype=np.float32)
                bw, bh = float(box_local[2] - box_local[0]), float(box_local[3] - box_local[1])
                expected = max(20.0, float(tracker.target_radius) * 2.6)
                # 剔除明显合框（宽或高异常膨胀）
                if bw > expected * 1.55 or bh > expected * 1.55 or bw < expected * 0.45 or bh < expected * 0.45:
                    skipped_merged += 1
                else:
                    cr = _box_chroma_ratio(tf.temporal_bgr, box_local)
                    if cr >= min_chroma_ratio:
                        img_out = tf.temporal_bgr
                        # 训练集反捷径增强：30% 概率在随机非目标处绘制纯灰准星，防止模型依赖残留准星
                        if split == "train" and rng.rand() < 0.30:
                            img_out = img_out.copy()
                            for _ in range(5):
                                rx = int(rng.randint(24, max(25, w - 24)))
                                ry = int(rng.randint(24, max(25, h - 24)))
                                if not (box_local[0] - 25 <= rx <= box_local[2] + 25 and box_local[1] - 25 <= ry <= box_local[3] + 25):
                                    cv2.circle(img_out, (rx, ry), 11, (220, 220, 220), 2)
                                    cv2.circle(img_out, (rx, ry), 13, (25, 25, 25), 1)
                                    cv2.line(img_out, (rx - 14, ry), (rx + 14, ry), (30, 30, 30), 1)
                                    cv2.line(img_out, (rx, ry - 14), (rx, ry + 14), (30, 30, 30), 1)
                                    break
                        _write_sample(
                            img_dir,
                            lbl_dir,
                            f"v{video_idx:03d}_f{frame_idx:05d}_s{eff_step}",
                            img_out,
                            box_local,
                        )
                        pos += 1
                    else:
                        skipped_low_chroma += 1
            frame_idx += 1
    finally:
        cap.release()

    return {
        "video": video_path.name,
        "split": split,
        "eff_step": eff_step,
        "pos": pos,
        "neg": neg,
        "skipped_merged": skipped_merged,
        "skipped_low_chroma": skipped_low_chroma,
    }


def harvest_photo1(
    photo1_dir: Path,
    out_dir: Path,
    *,
    max_neg: int = 300,
    max_synth_pos: int = 300,
    val_ratio: float = 0.2,
) -> dict:
    """利用 分类/photo1（352 局 750x500 无准心 1.75fps 采集）产出两类高价值样本：

    1. 硬负样本：同拍 8ms 相邻对配准后的近纯灰石盘（零准心、覆盖全图形与背景纹理，压制误报）；
    2. 100% 同外观合成硬正样本：从真实石盘裁取浮雕块并叠加椭圆边缘羽化，在漂移背景上做精确
       独立平移+旋转，生成像素级真值框的重叠/边缘截断/无准心 3 通道时序图。
    """
    cycles = sorted([d for d in photo1_dir.iterdir() if d.is_dir()]) if photo1_dir.exists() else []
    if not cycles:
        return {"photo1_cycles": 0, "train_neg": 0, "val_neg": 0, "train_pos": 0, "val_pos": 0}

    rng = np.random.RandomState(20261210)
    n_val_c = max(1, int(round(len(cycles) * val_ratio)))
    n_train_c = len(cycles) - n_val_c
    stats = {"photo1_cycles": len(cycles), "train_neg": 0, "val_neg": 0, "train_pos": 0, "val_pos": 0}

    # 1) 硬负样本：使用每局内真实 8ms 间隔对（背景仅微移，整体几乎纯灰，反映真实采集压缩噪声）
    neg_idx = 0
    for ci, cdir in enumerate(cycles):
        if neg_idx >= max_neg:
            break
        split = "train" if ci < n_train_c else "val"
        bmps = sorted(cdir.glob("*.bmp"))
        if len(bmps) < 8:
            continue
        # 挑中段无倒计时白字的一帧，构造纯灰静态石盘负样本
        pick = bmps[len(bmps) // 2]
        im = cv2.imdecode(np.fromfile(str(pick), np.uint8), cv2.IMREAD_COLOR)
        if im is None or im.size == 0:
            continue
        gray = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY)
        # 加极轻微独立通道噪声（σ=1.2）模拟配准插值底噪，防止模型过拟合完全零差
        noise = rng.normal(0.0, 1.2, (gray.shape[0], gray.shape[1], 3)).astype(np.float32)
        neg_img = np.clip(np.stack([gray, gray, gray], axis=-1).astype(np.float32) + noise, 0, 255).astype(np.uint8)
        _write_sample(out_dir / "images" / split, out_dir / "labels" / split, f"p1_c{ci:03d}_neg", neg_img, None)
        stats[f"{split}_neg"] += 1
        neg_idx += 1

    # 2) 零准心同外观独立运动合成硬正样本（强化真假外观 100% 一致 + 重叠 + 边缘截断）
    pos_idx = 0
    for ci, cdir in enumerate(cycles):
        if pos_idx >= max_synth_pos:
            break
        split = "train" if ci < n_train_c else "val"
        bmps = sorted(cdir.glob("*.bmp"))
        if len(bmps) < 10:
            continue
        im = cv2.imdecode(np.fromfile(str(bmps[len(bmps) // 2]), np.uint8), cv2.IMREAD_COLOR)
        if im is None or im.shape[0] < 300 or im.shape[1] < 400:
            continue
        h, w = im.shape[:2]
        gray = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY).astype(np.float32)
        # 从同一石盘中裁出一块真实石盘纹理图形（大小 90~140px），天然 100% 同外观同材质
        rad = int(rng.randint(46, 72))
        sz = rad * 2 + 1
        sx = int(rng.randint(rad + 10, w - rad - 10))
        sy = int(rng.randint(rad + 10, h - rad - 10))
        patch = gray[sy - rad:sy + rad + 1, sx - rad:sx + rad + 1].copy()
        # 制造柔和多边形/圆形浮雕蒙版（带 2px 明暗浮雕边，贴合真实游戏视觉特征）
        mask = np.zeros((sz, sz), dtype=np.float32)
        n_sides = int(rng.choice([3, 4, 5, 6, 16]))
        ang0 = float(rng.uniform(0, 2 * np.pi))
        if n_sides >= 12:
            cv2.circle(mask, (rad, rad), int(rad * 0.84), 1.0, -1)
        else:
            angs = ang0 + np.linspace(0, 2 * np.pi, n_sides, endpoint=False)
            pts = np.stack([rad + np.cos(angs) * rad * 0.88, rad + np.sin(angs) * rad * 0.88], axis=1).astype(np.int32)
            cv2.fillPoly(mask, [pts], 1.0)
        edge = cv2.Canny((mask * 255).astype(np.uint8), 50, 150).astype(np.float32) / 255.0
        edge = cv2.dilate(edge, np.ones((3, 3), np.uint8))
        # 浮雕边明暗对比增强
        patch_emboss = np.clip(patch + edge * rng.uniform(22.0, 42.0) - cv2.GaussianBlur(edge, (5, 5), 1.0) * 28.0, 0, 255)
        alpha = cv2.GaussianBlur(mask, (5, 5), 1.0)

        # 随机当前目标位置（20% 刻意贴边模拟边缘截断）、真实速度 (70~320 px/s) 与自转速度
        if rng.rand() < 0.20:
            edge_side = int(rng.randint(0, 4))
            if edge_side == 0:
                cx, cy = float(rng.uniform(rad * 0.55, rad * 1.05)), float(rng.uniform(rad, h - rad))
            elif edge_side == 1:
                cx, cy = float(rng.uniform(w - rad * 1.05, w - rad * 0.55)), float(rng.uniform(rad, h - rad))
            elif edge_side == 2:
                cx, cy = float(rng.uniform(rad, w - rad)), float(rng.uniform(rad * 0.55, rad * 1.05))
            else:
                cx, cy = float(rng.uniform(rad, w - rad)), float(rng.uniform(h - rad * 1.05, h - rad * 0.55))
        else:
            cx = float(rng.uniform(rad + 15, w - rad - 15))
            cy = float(rng.uniform(rad + 15, h - rad - 15))

        speed = float(rng.uniform(75.0, 320.0))
        theta = float(rng.uniform(0.0, 2.0 * np.pi))
        vx, vy = speed * np.cos(theta), speed * np.sin(theta)
        omega_deg = float(rng.uniform(-90.0, 90.0))
        near_dt = float(rng.uniform(0.045, 0.072))
        far_dt = float(rng.uniform(near_dt + 0.035, 0.140))

        channels = []
        for lag_s in (far_dt, near_dt, 0.0):
            # 对齐后的背景在三通道几乎重合（仅叠加微弱亚像素插值底噪）
            ch = gray + rng.normal(0.0, 0.9, gray.shape).astype(np.float32)
            px = cx - vx * lag_s
            py = cy - vy * lag_s
            rot_m = cv2.getRotationMatrix2D((rad, rad), -omega_deg * lag_s, 1.0)
            p_rot = cv2.warpAffine(patch_emboss, rot_m, (sz, sz), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
            a_rot = cv2.warpAffine(alpha, rot_m, (sz, sz), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)
            x1, y1 = int(round(px)) - rad, int(round(py)) - rad
            x2, y2 = x1 + sz, y1 + sz
            ix1, iy1 = max(0, x1), max(0, y1)
            ix2, iy2 = min(w, x2), min(h, y2)
            if ix2 > ix1 and iy2 > iy1:
                px1, py1 = ix1 - x1, iy1 - y1
                px2, py2 = px1 + (ix2 - ix1), py1 + (iy2 - iy1)
                a_sub = a_rot[py1:py2, px1:px2]
                ch[iy1:iy2, ix1:ix2] = ch[iy1:iy2, ix1:ix2] * (1.0 - a_sub) + p_rot[py1:py2, px1:px2] * a_sub
            channels.append(np.clip(ch, 0, 255).astype(np.uint8))

        temporal_bgr = np.stack(channels, axis=-1)
        box = np.array([max(0.0, cx - rad * 0.9), max(0.0, cy - rad * 0.9), min(float(w), cx + rad * 0.9), min(float(h), cy + rad * 0.9)], dtype=np.float32)
        _write_sample(out_dir / "images" / split, out_dir / "labels" / split, f"p1_c{ci:03d}_syn", temporal_bgr, box)
        stats[f"{split}_pos"] += 1
        pos_idx += 1

    return stats


def main() -> int:
    parser = argparse.ArgumentParser(description="Build temporal 3-channel YOLO dataset from real videos + photo1")
    parser.add_argument("--video-dir", type=str, default=str(ROOT / "分类" / "实际视频"))
    parser.add_argument("--photo1-dir", type=str, default="")
    parser.add_argument("--photo1-neg", type=int, default=300)
    parser.add_argument("--photo1-synth-pos", type=int, default=300)
    parser.add_argument("--out-dir", type=str, default=str(ROOT / "train" / "temporal_dataset"))
    parser.add_argument("--start-video", type=int, default=0, help="Start index into sorted video list (for incremental expansion)")
    parser.add_argument("--max-videos", type=int, default=45, help="Number of real videos to process")
    parser.add_argument("--val-ratio", type=float, default=0.2, help="Fraction of videos held out for val")
    parser.add_argument("--step-frames", type=int, default=0, help="0 = rotate 2/3/4 (30/20/15fps)")
    parser.add_argument("--save-stride", type=int, default=3)
    parser.add_argument("--max-per-video", type=int, default=75)
    args = parser.parse_args()

    os.environ.setdefault("LIE_YOLO_GRAPH", "1")
    vdir = Path(args.video_dir)
    all_videos = sorted(vdir.glob("*.mp4"))
    start = max(0, int(args.start_video))
    videos = all_videos[start:start + args.max_videos] if args.max_videos > 0 else all_videos[start:]

    out_dir = Path(args.out_dir)
    for split in ("train", "val"):
        (out_dir / "images" / split).mkdir(parents=True, exist_ok=True)
        (out_dir / "labels" / split).mkdir(parents=True, exist_ok=True)

    n_val = max(1, int(round(len(videos) * args.val_ratio))) if videos else 0
    n_train = max(0, len(videos) - n_val)

    t0 = time.perf_counter()
    records = []
    totals = {"train_pos": 0, "train_neg": 0, "val_pos": 0, "val_neg": 0}
    for local_idx, vp in enumerate(videos):
        v_idx = start + local_idx
        split = "train" if local_idx < n_train else "val"
        rec = process_one_video(
            vp,
            split,
            out_dir,
            video_idx=v_idx,
            step_frames=args.step_frames,
            save_stride=args.save_stride,
            max_samples_per_video=args.max_per_video,
        )
        records.append(rec)
        totals[f"{split}_pos"] += rec["pos"]
        totals[f"{split}_neg"] += rec["neg"]
        print(
            f"[{local_idx + 1:2d}/{len(videos)} (#{v_idx:02d})] ({split:5s}) {vp.name[:36]} "
            f"step={rec.get('eff_step')} pos={rec['pos']:2d} neg={rec['neg']} "
            f"skip_m={rec.get('skipped_merged',0)} skip_c={rec.get('skipped_low_chroma',0)}",
            flush=True,
        )

    p1_stats = {}
    if args.photo1_dir:
        p1_stats = harvest_photo1(
            Path(args.photo1_dir),
            out_dir,
            max_neg=args.photo1_neg,
            max_synth_pos=args.photo1_synth_pos,
            val_ratio=args.val_ratio,
        )
        print(f"[photo1] harvested: {p1_stats}", flush=True)

    yaml_text = (
        f"path: {out_dir.resolve().as_posix()}\n"
        f"train: images/train\n"
        f"val: images/val\n"
        f"names:\n"
        f"  0: target\n"
    )
    (out_dir / "dataset.yaml").write_text(yaml_text, encoding="utf-8")
    # 统计当前目录最终文件总数（含增量历史）
    final_counts = {
        f"{sp}_images": len(list((out_dir / "images" / sp).glob("*.jpg")))
        for sp in ("train", "val")
    }
    summary = {
        "elapsed_sec": round(time.perf_counter() - t0, 1),
        "start_video": start,
        "n_videos_batch": len(videos),
        "batch_totals": totals,
        "photo1": p1_stats,
        "final_counts": final_counts,
        "videos": records,
    }
    (out_dir / "summary_v2.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"\nDONE in {summary['elapsed_sec']}s | batch={totals} | photo1={p1_stats} | final={final_counts}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
