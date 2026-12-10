# -*- coding: utf-8 -*-
"""基于 `滑鼠001 (1).html`（只读）的 Headless WebGL2 自动化靶场评测脚本。

用途：
1. 复用 Headless Edge WebGL2 驱动，按指定难度挡位（1~5 档，含 3/4/5 档官方水波纹与小缩放）
   或指定官方图形（70 种：阶段 1 共 20 种 + 阶段 2 共 50 种）生成连续多帧轨迹与 GPU `uHitTest=1` 真值框；
2. 端到端回放真实 `TemporalYoloTracker`（`TemporalAssembler` + `YOLO11n` + `MotionDecoder`），
   支持同帧序列上并排对比多个权重（如 v2 vs v3）；
3. 输出分挡位与总体的：检出/命中率（`hit@25px%` / `hit@15px%` / `TRACK%`）、
   纯水波纹零目标误报率（`FP%`）、中心定位误差（`mean / p50 / p90 px`）与单帧耗时。

用法：
    python tools/eval_html_sim_range.py --levels 1,2,3,4,5 --episodes-per-level 10
    python tools/eval_html_sim_range.py --levels 3,4,5 --compare-weights v2=models/lie_yolo11n_temporal.pt v3=models/lie_yolo11n_temporal_v3.pt
    python tools/eval_html_sim_range.py --shapes s1:0,s2:12,s2:49 --levels 5
"""

from __future__ import annotations

import argparse
import http.server
import json
import math
import os
import re
import shutil
import socketserver
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.harvest_html_sim_dataset import DEFAULT_HTML, find_browser

RANGE_JS = r"""
window.__START_RANGE__ = async function(scene) {
  const cfg = window.__RANGE_CFG__ || { episodes: [], seed: 2026 };
  let _s = (cfg.seed >>> 0) || 2026;
  const rand = () => {
    _s = (_s + 0x6D2B79F5) >>> 0;
    let t = Math.imul(_s ^ (_s >>> 15), 1 | _s);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
  const randRange = (a, b) => a + rand() * (b - a);

  const W = 750, H = 500;
  const gl = scene.native.gl;
  const loc = scene.native.locations;
  const rgba = new Uint8Array(W * H * 4);
  const grayBuf = new Uint8Array(W * H);

  function readTopDownGray() {
    gl.readPixels(0, 0, W, H, gl.RGBA, gl.UNSIGNED_BYTE, rgba);
    for (let y = 0; y < H; y++) {
      const srcRow = (H - 1 - y) * W * 4;
      const dstRow = y * W;
      for (let x = 0; x < W; x++) {
        const i = srcRow + x * 4;
        grayBuf[dstRow + x] = (0.299 * rgba[i] + 0.587 * rgba[i + 1] + 0.114 * rgba[i + 2] + 0.5) | 0;
      }
    }
  }

  function renderArena(clockVal, tx, ty, opacity, counterOffset) {
    scene.native.set(15, [clockVal / 20, clockVal, clockVal * 2, clockVal * 3]);
    scene.native.set(130, [(tx - 375) / 500, (ty - 250) / 500, 5, 5]);
    scene.native.set(131, [1, 1, 1, opacity]);
    scene.native.cb[544] = counterOffset;
    scene.native.render();
  }

  function renderHitMaskBBox() {
    gl.useProgram(scene.native.program);
    gl.uniform4fv(loc["cb0[0]"], scene.native.cb);
    gl.uniform1i(loc.uHitTest, 1);
    gl.uniform1i(loc.uProbeEnabled, 0);
    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    gl.viewport(0, 0, W, H);
    gl.drawArrays(gl.TRIANGLES, 0, 3);
    gl.readPixels(0, 0, W, H, gl.RGBA, gl.UNSIGNED_BYTE, rgba);
    let minX = W, minY = H, maxX = -1, maxY = -1, area = 0;
    for (let y = 0; y < H; y++) {
      const srcRow = (H - 1 - y) * W * 4;
      for (let x = 0; x < W; x++) {
        if (rgba[srcRow + x * 4] > 127) {
          area++;
          if (x < minX) minX = x;
          if (x > maxX) maxX = x;
          if (y < minY) minY = y;
          if (y > maxY) maxY = y;
        }
      }
    }
    return { minX, minY, maxX, maxY, area };
  }

  scene.paused = true;
  const fps = cfg.fps || 30.0;
  const dt = 1.0 / fps;
  let totalFrames = 0;

  try {
    for (let eIdx = 0; eIdx < cfg.episodes.length; eIdx++) {
      const ep = cfg.episodes[eIdx];
      scene.configure({ stage: ep.stage, shape: ep.shape, level: ep.level, speed: 1, path: "random" });
      const clock0 = randRange(4.0, 22.0);
      const counter0 = randRange(180, 700);
      const isNeg = !!ep.is_neg;
      const nFrames = ep.frames || 24;

      // 构造连续平滑 + 碰壁反弹轨迹
      let tx = isNeg ? -2500 : randRange(120, W - 120);
      let ty = isNeg ? -2500 : randRange(100, H - 100);
      const speed = randRange(80, 240);
      let ang = randRange(0, Math.PI * 2);
      const turnRate = randRange(-1.4, 1.4);

      for (let f = 0; f < nFrames; f++) {
        const tRel = f * dt;
        if (!isNeg && f > 0) {
          ang += turnRate * dt;
          let vx = Math.cos(ang) * speed;
          let vy = Math.sin(ang) * speed;
          tx += vx * dt;
          ty += vy * dt;
          if (tx < 75) { tx = 75; ang = Math.PI - ang; }
          if (tx > W - 75) { tx = W - 75; ang = Math.PI - ang; }
          if (ty < 70) { ty = 70; ang = -ang; }
          if (ty > H - 70) { ty = H - 70; ang = -ang; }
        }
        renderArena(clock0 + tRel, tx, ty, 0.0, counter0 + tRel * 33.3);
        readTopDownGray();

        let bbox = null;
        if (!isNeg) {
          const m = renderHitMaskBBox();
          if (m.area >= 80 && m.maxX > m.minX + 4 && m.maxY > m.minY + 4) {
            bbox = [m.minX, m.minY, m.maxX + 1, m.maxY + 1];
          }
        }
        const meta = {
          ep_idx: eIdx,
          frame_idx: f,
          n_frames: nFrames,
          t_rel: tRel,
          level_1based: ep.level + 1,
          stage: ep.stage,
          shape: ep.shape,
          is_neg: isNeg,
          bbox,
        };
        let okPost = false;
        let lastErr = null;
        for (let attempt = 0; attempt < 4; attempt++) {
          try {
            const resp = await fetch("/frame", {
              method: "POST",
              headers: { "X-Meta": JSON.stringify(meta) },
              body: grayBuf,
            });
            if (resp.ok) { okPost = true; break; }
            lastErr = new Error("POST /frame status " + resp.status);
          } catch (e) {
            lastErr = e;
          }
          await new Promise(r => setTimeout(r, 50 * (attempt + 1)));
        }
        if (!okPost) throw lastErr || new Error("POST /frame failed");
        totalFrames++;
      }
    }
    await fetch("/done", { method: "POST", body: JSON.stringify({ ok: true, totalFrames }) });
  } catch (err) {
    await fetch("/done", { method: "POST", body: JSON.stringify({ ok: false, totalFrames, error: String(err) }) });
  }
};
"""


def parse_shapes(spec: str) -> list[tuple[int, int]]:
    """解析图形规格，如 's1:0,s2:12,s2:49'；空字符串返回全部 70 种官方图形。"""
    if not spec.strip():
        out = [(1, i) for i in range(20)] + [(2, i) for i in range(50)]
        return out
    out: list[tuple[int, int]] = []
    for tok in spec.split(","):
        tok = tok.strip().lower()
        if not tok:
            continue
        m = re.match(r"^s?([12]):(\d+)$", tok)
        if not m:
            raise ValueError(f"无效图形标识 {tok!r}，格式示例：s1:0,s2:15")
        st, sh = int(m.group(1)), int(m.group(2))
        max_sh = 20 if st == 1 else 50
        if not (0 <= sh < max_sh):
            raise ValueError(f"阶段 {st} 图形编号越界：{sh}（允许 0..{max_sh - 1}）")
        out.append((st, sh))
    return out


def build_episode_plan(
    levels_1based: list[int],
    shapes: list[tuple[int, int]],
    *,
    episodes_per_level: int = 10,
    neg_per_level: int = 3,
    frames_per_episode: int = 24,
    neg_frames: int = 15,
) -> list[dict]:
    """构造覆盖指定难度挡位与图形的正/负靶场测试序列。"""
    episodes: list[dict] = []
    cursor = 0
    for lv1 in levels_1based:
        lv0 = lv1 - 1
        for _ in range(episodes_per_level):
            st, sh = shapes[cursor % len(shapes)]
            cursor += 1
            episodes.append(
                {
                    "stage": st,
                    "shape": sh,
                    "level": lv0,
                    "is_neg": False,
                    "frames": int(frames_per_episode),
                }
            )
        for k in range(neg_per_level):
            st, sh = shapes[(cursor + k) % len(shapes)]
            episodes.append(
                {
                    "stage": st,
                    "shape": sh,
                    "level": lv0,
                    "is_neg": True,
                    "frames": int(neg_frames),
                }
            )
    return episodes


def _make_metrics_bucket() -> dict:
    return {
        "pos_frames": 0,
        "raw_det_frames": 0,
        "track_frames": 0,
        "hit25_frames": 0,
        "hit15_frames": 0,
        "errs": [],
        "neg_frames": 0,
        "neg_fp_frames": 0,
        "total_ms": [],
    }


def _summarize_bucket(b: dict) -> dict:
    pf = max(1, b["pos_frames"])
    nf = b["neg_frames"]
    errs = np.array(b["errs"], dtype=np.float64) if b["errs"] else np.array([], dtype=np.float64)
    tms = np.array(b["total_ms"], dtype=np.float64) if b["total_ms"] else np.array([], dtype=np.float64)
    return {
        "pos_frames": b["pos_frames"],
        "raw_det_pct": round(100.0 * b["raw_det_frames"] / pf, 2) if b["pos_frames"] else None,
        "track_pct": round(100.0 * b["track_frames"] / pf, 2) if b["pos_frames"] else None,
        "hit25_pct": round(100.0 * b["hit25_frames"] / pf, 2) if b["pos_frames"] else None,
        "hit15_pct": round(100.0 * b["hit15_frames"] / pf, 2) if b["pos_frames"] else None,
        "err_mean_px": round(float(errs.mean()), 2) if len(errs) else None,
        "err_p50_px": round(float(np.median(errs)), 2) if len(errs) else None,
        "err_p90_px": round(float(np.percentile(errs, 90)), 2) if len(errs) else None,
        "neg_frames": nf,
        "fp_pct": round(100.0 * b["neg_fp_frames"] / nf, 2) if nf else None,
        "mean_ms": round(float(tms.mean()), 2) if len(tms) else None,
    }


def _step_temporal_tracker(
    tracker,
    arena_bgr: np.ndarray,
    t_rel: float,
    *,
    reset_episode: bool,
    init_xy: tuple[float, float] | None = None,
) -> dict:
    """用固定边框包装 750×500 石盘并步进真实 TemporalYoloTracker（模拟倒计时锁定初始位置后的运动跟踪）。"""
    from tracker.baseline_tracker import TrackResult

    h0, w0 = arena_bgr.shape[:2]
    pad = 40
    full = np.full((h0 + pad * 2, w0 + pad * 2, 3), 64, dtype=np.uint8)
    full[pad : pad + h0, pad : pad + w0] = arena_bgr
    if reset_episode or not tracker.acquired:
        tracker.reset()
        tracker._acquirer.dialog_roi = (pad, pad, w0, h0)
        tracker._acquirer.target_radius = 45.0
        ix, iy = init_xy if init_xy is not None else (w0 * 0.5, h0 * 0.5)
        init_r = TrackResult(pad + ix, pad + iy, 0.9, True, dialog_roi=(pad, pad, w0, h0))
        tracker._start(full, init_r, t_rel)
        tracker._white_finished = True
    res_t = tracker._track(full, t_rel)
    st = tracker.stage_ms or {}
    cands = []
    for c in (tracker.candidates or []):
        if "box" in c and len(c["box"]) == 4:
            bx1, by1, bx2, by2 = c["box"]
            cands.append((0.5 * (bx1 + bx2) - pad, 0.5 * (by1 + by2) - pad))
        elif "center" in c:
            cands.append((float(c["center"][0] - pad), float(c["center"][1] - pad)))
    return {
        "x": float(res_t.x - pad),
        "y": float(res_t.y - pad),
        "mode": str(tracker.mode),
        "conf": float(tracker.confidence),
        "n_cands": len(tracker.candidates),
        "cand_centers": cands,
        "total_ms": float(st.get("total", 0.0)),
    }


def main() -> int:
    ap = argparse.ArgumentParser(description="HTML WebGL2 自动化靶场评测（分挡位/图形评测 TemporalYoloTracker）")
    ap.add_argument("--html", type=str, default=str(DEFAULT_HTML))
    ap.add_argument("--levels", type=str, default="1,2,3,4,5", help="逗号分隔的 1~5 难度挡位")
    ap.add_argument("--shapes", type=str, default="", help="可选图形列表，如 s1:0,s2:15（默认轮换全部 70 种）")
    ap.add_argument("--episodes-per-level", type=int, default=14, help="每挡位正样本连续轨迹局数（14×5=70 恰好全覆盖 70 种图形）")
    ap.add_argument("--neg-per-level", type=int, default=3, help="每挡位纯水波纹零目标局数")
    ap.add_argument("--frames", type=int, default=24, help="每正样本局帧数（30 FPS，前 4 帧用于填满 100ms 时序缓冲）")
    ap.add_argument("--fps", type=float, default=30.0)
    ap.add_argument("--warmup-frames", type=int, default=4)
    ap.add_argument("--weights", type=str, default="", help="单个权重路径（默认 models/lie_yolo11n_temporal.pt）")
    ap.add_argument("--compare-weights", nargs="+", default=[], help="同帧并排对比多个权重（格式 label=path）")
    ap.add_argument("--seed", type=int, default=20261210)
    ap.add_argument("--out", type=str, default=str(ROOT / "outputs" / "html_sim_range_eval.json"))
    args = ap.parse_args()

    os.environ["LIE_TRACK_PROFILE"] = "1"
    os.environ["LIE_YOLO_GRAPH"] = "1"
    from tracker.temporal_yolo_tracker import TemporalYoloTracker

    html_path = Path(args.html)
    if not html_path.is_file():
        raise FileNotFoundError(f"找不到模拟器 HTML：{html_path}")

    levels = [int(x.strip()) for x in args.levels.split(",") if x.strip()]
    for lv in levels:
        if lv not in (1, 2, 3, 4, 5):
            raise ValueError(f"难度挡位必须在 1~5，收到 {lv}")
    shapes = parse_shapes(args.shapes)
    episodes = build_episode_plan(
        levels,
        shapes,
        episodes_per_level=args.episodes_per_level,
        neg_per_level=args.neg_per_level,
        frames_per_episode=args.frames,
    )

    # 加载所有待测权重（同一套 WebGL2 帧流同台评测，零渲染方差）
    specs: list[tuple[str, Path | None]] = []
    if args.compare_weights:
        for idx, item in enumerate(args.compare_weights):
            if "=" in item:
                lbl, wp = item.split("=", 1)
                specs.append((lbl.strip(), Path(wp.strip())))
            else:
                p = Path(item.strip())
                specs.append((p.stem or f"m{idx}", p))
    else:
        specs.append(("temporal", Path(args.weights) if args.weights else None))

    trackers = {lbl: TemporalYoloTracker(weights=wp) for lbl, wp in specs}
    metrics = {
        lbl: {"overall": _make_metrics_bucket(), "by_level": {str(lv): _make_metrics_bucket() for lv in levels}}
        for lbl, _ in specs
    }

    raw_html = html_path.read_text(encoding="utf-8", errors="ignore")
    raw_html = re.sub(r'<meta\s+http-equiv="Content-Security-Policy"[^>]*>', "", raw_html, count=1, flags=re.I)
    anchor = "function R(A){n=A,n.configure(J())"
    if anchor not in raw_html:
        raise RuntimeError("HTML 中未找到初始化锚点 function R(A)")
    cfg_js = json.dumps({"episodes": episodes, "fps": float(args.fps), "seed": int(args.seed)})
    inject = (
        f"<script>window.__RANGE_CFG__={cfg_js};\n"
        f"{RANGE_JS}\n</script></body>"
    )
    hooked_html = raw_html.replace(
        anchor,
        "function R(A){n=A,n.configure(J()),setTimeout(()=>window.__START_RANGE__&&window.__START_RANGE__(A),80)",
        1,
    )
    parts = hooked_html.rsplit("</body>", 1)
    if len(parts) != 2:
        raise RuntimeError("HTML 中未找到结束标签 </body>")
    html_bytes = (parts[0] + inject + parts[1]).encode("utf-8")

    eval_lock = threading.Lock()
    done_evt = threading.Event()
    done_info: dict = {}
    t_start = time.perf_counter()

    class Handler(http.server.BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, fmt, *a):
            pass

        def _send_empty(self, code: int = 200):
            self.send_response(code)
            self.send_header("Content-Length", "0")
            self.send_header("Connection", "keep-alive")
            self.end_headers()

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(html_bytes)))
                self.send_header("Connection", "keep-alive")
                self.end_headers()
                self.wfile.write(html_bytes)
                self.wfile.flush()
            else:
                self._send_empty(404)

        def do_POST(self):
            clen = int(self.headers.get("Content-Length", "0"))
            body = self.rfile.read(clen) if clen > 0 else b""
            if self.path == "/done":
                try:
                    done_info.update(json.loads(body.decode("utf-8")))
                except Exception:
                    done_info["ok"] = False
                self._send_empty(200)
                done_evt.set()
                return
            if self.path == "/frame":
                meta = json.loads(self.headers.get("X-Meta", "{}"))
                W, H = 750, 500
                if len(body) != W * H:
                    self._send_empty(400)
                    return
                gray = np.frombuffer(body, dtype=np.uint8).reshape(H, W)
                bgr = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
                fidx = int(meta["frame_idx"])
                t_rel = float(meta["t_rel"])
                lv_key = str(int(meta["level_1based"]))
                is_neg = bool(meta["is_neg"])
                bbox = meta.get("bbox")
                is_eval = fidx >= args.warmup_frames

                init_xy = (
                    (0.5 * (bbox[0] + bbox[2]), 0.5 * (bbox[1] + bbox[3]))
                    if (fidx == 0 and not is_neg and bbox is not None)
                    else None
                )
                with eval_lock:
                    for lbl, tr in trackers.items():
                        step = _step_temporal_tracker(tr, bgr, t_rel, reset_episode=(fidx == 0), init_xy=init_xy)
                        if not is_eval:
                            continue
                        buckets = (metrics[lbl]["overall"], metrics[lbl]["by_level"][lv_key])
                        for b in buckets:
                            if step["total_ms"] > 0.0:
                                b["total_ms"].append(step["total_ms"])
                            if is_neg:
                                b["neg_frames"] += 1
                                if step["n_cands"] > 0 or step["mode"] == "TRACK":
                                    b["neg_fp_frames"] += 1
                            elif bbox is not None:
                                b["pos_frames"] += 1
                                gt_cx = 0.5 * (bbox[0] + bbox[2])
                                gt_cy = 0.5 * (bbox[1] + bbox[3])
                                if any(math.hypot(cx - gt_cx, cy - gt_cy) <= 25.0 for cx, cy in step["cand_centers"]):
                                    b["raw_det_frames"] += 1
                                if step["mode"] == "TRACK":
                                    b["track_frames"] += 1
                                    err = math.hypot(step["x"] - gt_cx, step["y"] - gt_cy)
                                    b["errs"].append(err)
                                    if err <= 25.0:
                                        b["hit25_frames"] += 1
                                    if err <= 15.0:
                                        b["hit15_frames"] += 1
                self._send_empty(200)
                return
            self._send_empty(404)

    class ThreadedTCP(socketserver.ThreadingMixIn, http.server.HTTPServer):
        daemon_threads = True

    srv = ThreadedTCP(("127.0.0.1", 0), Handler)
    port = srv.server_address[1]
    threading.Thread(target=srv.serve_forever, daemon=True).start()

    browser = find_browser()
    prof_dir = Path(tempfile.mkdtemp(prefix="edge_range_"))
    url = f"http://127.0.0.1:{port}/"
    cmd = [
        str(browser),
        "--headless=new",
        "--no-proxy-server",
        "--use-gl=angle",
        "--use-angle=d3d11",
        "--enable-webgl",
        "--ignore-gpu-blocklist",
        "--disable-background-timer-throttling",
        "--disable-renderer-backgrounding",
        "--no-first-run",
        "--no-default-browser-check",
        f"--user-data-dir={prof_dir}",
        "--window-size=900,700",
        url,
    ]
    print(
        f"[range] Launching {browser.name} -> {len(episodes)} episodes "
        f"(levels={levels}, models={[s[0] for s in specs]})",
        flush=True,
    )
    proc = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        if not done_evt.wait(timeout=600.0):
            raise TimeoutError("HTML WebGL2 靶场评测超时")
    finally:
        try:
            proc.terminate()
            proc.wait(timeout=5.0)
        except Exception:
            try:
                proc.kill()
            except Exception:
                pass
        srv.shutdown()
        srv.server_close()
        shutil.rmtree(prof_dir, ignore_errors=True)

    summary = {}
    for lbl, _ in specs:
        summary[lbl] = {
            "overall": _summarize_bucket(metrics[lbl]["overall"]),
            "by_level": {lv: _summarize_bucket(b) for lv, b in metrics[lbl]["by_level"].items()},
        }

    print(f"\n================ HTML SIM RANGE EVAL ({time.perf_counter() - t_start:.1f}s) ================")
    for lbl, data in summary.items():
        ov = data["overall"]
        print(
            f"\n[{lbl}] OVERALL: raw_det@25={ov['raw_det_pct']}% | TRACK={ov['track_pct']}% | "
            f"hit@25={ov['hit25_pct']}% | hit@15={ov['hit15_pct']}% | "
            f"err(mean/p50/p90)={ov['err_mean_px']}/{ov['err_p50_px']}/{ov['err_p90_px']}px | "
            f"FP={ov['fp_pct']}% ({ov['neg_frames']}f) | mean={ov['mean_ms']}ms"
        )
        for lv in [str(x) for x in levels]:
            d = data["by_level"][lv]
            print(
                f"  Level {lv}: raw_det@25={d['raw_det_pct']}% | TRACK={d['track_pct']}% | "
                f"hit@25={d['hit25_pct']}% | hit@15={d['hit15_pct']}% | "
                f"err={d['err_mean_px']}/{d['err_p50_px']}/{d['err_p90_px']}px | FP={d['fp_pct']}%"
            )

    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(
        json.dumps({"done_info": done_info, "levels": levels, "summary": summary}, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )
    print(f"\nSaved HTML range report: {out_path}", flush=True)
    return 0 if done_info.get("ok") else 1


if __name__ == "__main__":
    raise SystemExit(main())
