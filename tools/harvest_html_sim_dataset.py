"""从 `滑鼠001 (1).html`（只读）自动批量采集 70 种官方图形 × 5 难度挡位（含原版水波纹）
的 3 通道时序灰度图训练数据集（精确 GPU uHitTest 真值框，零人工标框误差）。

工作原理：
1. 在本机回环启动临时 HTTP 服务，向内存中的 HTML 副本注入采集脚本（绝不修改原文件）；
2. 启动本机 `msedge.exe`（Headless WebGL2 GPU）直接步进原版 `#version 300 es` 着色器：
   - 覆盖阶段 1（20 种基础图形）+ 阶段 2（50 种扩展图形）共 70 种图形；
   - 覆盖 5 个官方难度挡位（重点加权 3/4/5 档：含官方水波纹 flags=2/4、小缩放 0.035、高速背景漂移）；
   - 精确渲染 `t-far / t-near / t` 三帧无光标 750×500 画面 + `uHitTest=1` GPU 像素级真值掩码；
3. Python 端在进入生产 `TemporalAssembler` 前叠加真实场景干扰增强：
   - 额外多频动态水波纹折射扭曲（35% 样本）；
   - 独立运动的真实 `Mobile_cursor_17.png` 绿色准心穿行（25% 样本，交由生产级像素掩码与 TELEA 修补）；
   - 采集卡 MJPG/JPEG 压缩与微模糊/亮度漂移（35% 样本）；
   - 10% 纯水波纹/纯背景漂移零目标硬负样本（压制水波纹误报）。
"""

from __future__ import annotations

import argparse
import http.server
import json
import math
import os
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

from tracker.temporal_assembler import TemporalAssembler

DEFAULT_HTML = ROOT / "滑鼠001 (1).html"
DEFAULT_RETICLE = ROOT / "assets" / "cursors" / "Mobile_cursor_17.png"
EDGE_CANDIDATES = (
    Path(r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe"),
    Path(r"C:\Program Files\Microsoft\Edge\Application\msedge.exe"),
    Path(r"C:\Program Files\Google\Chrome\Application\chrome.exe"),
)

HARVEST_JS = r"""
window.__START_HARVEST__ = async function(scene) {
  const cfg = window.__HARVEST_CFG__ || { total: 100, valRatio: 0.10, seed: 2026 };
  // 简易可复现 PRNG (Mulberry32)
  let _s = (cfg.seed >>> 0) || 2026;
  const rand = () => {
    _s = (_s + 0x6D2B79F5) >>> 0;
    let t = Math.imul(_s ^ (_s >>> 15), 1 | _s);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
  const randRange = (a, b) => a + rand() * (b - a);
  const pick = (arr) => arr[Math.floor(rand() * arr.length)];

  const W = 750, H = 500;
  const gl = scene.native.gl;
  const loc = scene.native.locations;
  const rgba = new Uint8Array(W * H * 4);
  const frameBuf = new Uint8Array(W * H * 3); // 3 frames grayscale (top-down)

  function readTopDownGray(dstOffset) {
    gl.readPixels(0, 0, W, H, gl.RGBA, gl.UNSIGNED_BYTE, rgba);
    for (let y = 0; y < H; y++) {
      const srcRow = (H - 1 - y) * W * 4;
      const dstRow = dstOffset + y * W;
      for (let x = 0; x < W; x++) {
        const i = srcRow + x * 4;
        // ITU-R BT.601 luma matching cv2.COLOR_BGR2GRAY
        frameBuf[dstRow + x] = (0.299 * rgba[i] + 0.587 * rgba[i + 1] + 0.114 * rgba[i + 2] + 0.5) | 0;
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

  // 构造全部 70 种图形列表：阶段 1 (20) + 阶段 2 (50)
  const allShapes = [];
  for (let i = 0; i < 20; i++) allShapes.push({ stage: 1, shape: i });
  for (let i = 0; i < 50; i++) allShapes.push({ stage: 2, shape: i });

  // 挡位加权分布：重点加强 3/4/5 档（含官方水波纹 flags=2/4 与小比例 0.035）
  const levelPool = [0, 1, 2, 2, 3, 3, 3, 4, 4, 4];
  // 模拟多帧率下的近/远时间跨度（60 / 30 / 20 / 15 FPS）
  const lagPool = [
    [0.050, 0.100],
    [0.050, 0.100],
    [0.033, 0.083],
    [0.067, 0.133],
    [0.045, 0.115],
  ];

  // 暂停 Phaser 自动渲染循环以免抢占同一个 WebGL 上下文
  scene.paused = true;

  const total = cfg.total;
  const startIdx = cfg.startIdx || 0;
  let sent = 0;
  try {
    for (let idx = startIdx; idx < total; idx++) {
      const sp = allShapes[idx % allShapes.length];
      const level = levelPool[Math.floor(rand() * levelPool.length)];
      scene.configure({ stage: sp.stage, shape: sp.shape, level: level, speed: 1, path: "random" });

      const isNeg = rand() < 0.09; // ~9% 纯水波纹/背景漂移无目标硬负样本
      const [dtNear, dtFar] = pick(lagPool);
      const clockCur = randRange(3.5, 26.0);
      const counterCur = randRange(180, 900);
      // 92% 全透明石雕浮雕，8% 刚结束倒计时的微半透明过渡
      const opacity = rand() < 0.92 ? 0.0 : randRange(0.05, 0.35);

      // 构造真实运动轨迹（涵盖低速/中速/高速、弯道加速、贴边截断）
      const edgeCase = rand() < 0.18;
      let tx, ty;
      if (isNeg) {
        // 把真目标藏在视口极远处，只保留背景滚动+假诱饵+原版水波纹！
        tx = -2500;
        ty = -2500;
      } else if (edgeCase) {
        const side = Math.floor(rand() * 4);
        if (side === 0) { tx = randRange(18, 65); ty = randRange(50, 450); }
        else if (side === 1) { tx = randRange(685, 732); ty = randRange(50, 450); }
        else if (side === 2) { tx = randRange(60, 690); ty = randRange(18, 60); }
        else { tx = randRange(60, 690); ty = randRange(440, 482); }
      } else {
        tx = randRange(75, 675);
        ty = randRange(65, 435);
      }

      const speed = randRange(45, 290);
      const theta = randRange(0, Math.PI * 2);
      const vx = Math.cos(theta) * speed;
      const vy = Math.sin(theta) * speed;
      const ax = randRange(-450, 450);
      const ay = randRange(-450, 450);

      const posAt = (dtBack) => {
        if (isNeg) return [-2500, -2500];
        const px = tx - vx * dtBack + 0.5 * ax * dtBack * dtBack;
        const py = ty - vy * dtBack + 0.5 * ay * dtBack * dtBack;
        return [px, py];
      };
      const [fx, fy] = posAt(dtFar);
      const [nx, ny] = posAt(dtNear);

      // 1) 渲染 t - far
      renderArena(clockCur - dtFar, fx, fy, opacity, Math.max(10, counterCur - dtFar * 33.3));
      readTopDownGray(0);

      // 2) 渲染 t - near
      renderArena(clockCur - dtNear, nx, ny, opacity, Math.max(10, counterCur - dtNear * 33.3));
      readTopDownGray(W * H);

      // 3) 渲染 t (current)
      renderArena(clockCur, tx, ty, opacity, counterCur);
      readTopDownGray(W * H * 2);

      // 4) GPU 精确真值掩码
      let bbox = null;
      if (!isNeg) {
        const m = renderHitMaskBBox();
        if (m.area < 120 || m.maxX <= m.minX + 6 || m.maxY <= m.minY + 6) {
          continue; // 越出太狠则跳过
        }
        bbox = [m.minX, m.minY, m.maxX + 1, m.maxY + 1];
      }

      const split = (idx % 10 === 9) ? "val" : "train";
      const meta = {
        idx,
        split,
        stage: sp.stage,
        shape: sp.shape,
        level,
        dt_near: dtNear,
        dt_far: dtFar,
        opacity,
        is_neg: isNeg,
        bbox,
      };
      let okPost = false;
      let lastErr = null;
      for (let attempt = 0; attempt < 4; attempt++) {
        try {
          const resp = await fetch("/sample", {
            method: "POST",
            headers: { "X-Meta": JSON.stringify(meta) },
            body: frameBuf,
          });
          if (resp.ok) { okPost = true; break; }
          lastErr = new Error("POST /sample status " + resp.status);
        } catch (e) {
          lastErr = e;
        }
        await new Promise(r => setTimeout(r, 80 * (attempt + 1)));
      }
      if (!okPost) throw lastErr || new Error("POST /sample failed");
      sent++;
    }
    await fetch("/done", { method: "POST", body: JSON.stringify({ ok: true, sent }) });
  } catch (err) {
    await fetch("/done", { method: "POST", body: JSON.stringify({ ok: false, sent, error: String(err) }) });
  }
};
"""


def _apply_water_ripple_3frames(
    grays: list[np.ndarray],
    rng: np.random.RandomState,
    dts: tuple[float, float, float] = (0.0, 0.05, 0.10),
) -> list[np.ndarray]:
    """叠加逼真多频动态水波纹折射扭曲（三帧按实际时间跨度连续演进，模拟强水波干扰）。"""
    h, w = grays[0].shape
    yy, xx = np.mgrid[0:h, 0:w].astype(np.float32)
    # 两组交叉行波 + 一组局部环形涟漪（克制幅值，在原版着色器 3/4/5 档水波纹之上做逼真微扰）
    kx1, ky1 = rng.uniform(-0.04, 0.04), rng.uniform(-0.04, 0.04)
    kx2, ky2 = rng.uniform(-0.05, 0.05), rng.uniform(-0.05, 0.05)
    amp1 = rng.uniform(0.45, 1.35)
    amp2 = rng.uniform(0.35, 0.95)
    ph1, ph2 = rng.uniform(0, math.tau), rng.uniform(0, math.tau)
    omega1, omega2 = rng.uniform(4.0, 9.0), rng.uniform(5.0, 11.0)
    # 环形波源
    rcx, rcy = rng.uniform(80, w - 80), rng.uniform(60, h - 60)
    dist_r = np.hypot(xx - rcx, yy - rcy)
    r_env = np.exp(-dist_r / rng.uniform(140.0, 260.0))
    r_amp = rng.uniform(0.4, 1.15)
    r_k = rng.uniform(0.06, 0.13)
    r_ph = rng.uniform(0, math.tau)

    out = []
    for g, t_step in zip(grays, dts):
        dx = (
            amp1 * np.sin(xx * kx1 + yy * ky1 + ph1 + omega1 * t_step)
            + r_amp * r_env * np.sin(dist_r * r_k - 7.5 * t_step + r_ph)
        )
        dy = (
            amp2 * np.cos(xx * kx2 + yy * ky2 + ph2 + omega2 * t_step)
            + r_amp * r_env * np.cos(dist_r * r_k - 7.5 * t_step + r_ph)
        )
        map_x = np.clip(xx + dx, 0, w - 1).astype(np.float32)
        map_y = np.clip(yy + dy, 0, h - 1).astype(np.float32)
        warped = cv2.remap(g, map_x, map_y, interpolation=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
        # 轻度水波高光/暗纹调制
        shimmer = 1.0 + 0.04 * np.sin(xx * kx1 + yy * ky1 + ph1 + omega1 * t_step)
        warped = np.clip(warped.astype(np.float32) * shimmer, 0, 255).astype(np.uint8)
        out.append(warped)
    return out


def _overlay_green_reticle(
    bgr: np.ndarray,
    reticle_bgra: np.ndarray,
    cx: float,
    cy: float,
) -> np.ndarray:
    """将真实 38x38 BGRA 绿色准心贴合到 BGR 石盘帧上。"""
    h, w = bgr.shape[:2]
    rh, rw = reticle_bgra.shape[:2]
    x0 = int(round(cx - rw / 2.0))
    y0 = int(round(cy - rh / 2.0))
    sx0, sy0 = max(0, -x0), max(0, -y0)
    dx0, dy0 = max(0, x0), max(0, y0)
    dx1, dy1 = min(w, x0 + rw), min(h, y0 + rh)
    if dx1 <= dx0 or dy1 <= dy0:
        return bgr
    out = bgr.copy()
    sub_r = reticle_bgra[sy0:sy0 + (dy1 - dy0), sx0:sx0 + (dx1 - dx0)]
    alpha = (sub_r[:, :, 3:4].astype(np.float32) / 255.0)
    roi = out[dy0:dy1, dx0:dx1].astype(np.float32)
    out[dy0:dy1, dx0:dx1] = np.clip(sub_r[:, :, :3].astype(np.float32) * alpha + roi * (1.0 - alpha), 0, 255).astype(np.uint8)
    return out


def _degrade_capture(bgr: np.ndarray, rng: np.random.RandomState) -> np.ndarray:
    """模拟 UVC 采集卡 MJPG 压缩 + 微模糊 + 轻度亮度漂移。"""
    out = bgr
    if rng.rand() < 0.55:
        q = int(rng.randint(68, 92))
        ok, enc = cv2.imencode(".jpg", out, [int(cv2.IMWRITE_JPEG_QUALITY), q])
        if ok:
            out = cv2.imdecode(enc, cv2.IMREAD_COLOR)
    if rng.rand() < 0.35:
        out = cv2.GaussianBlur(out, (3, 3), float(rng.uniform(0.4, 0.85)))
    if rng.rand() < 0.45:
        gain = float(rng.uniform(0.88, 1.12))
        bias = float(rng.uniform(-10.0, 10.0))
        out = np.clip(out.astype(np.float32) * gain + bias, 0, 255).astype(np.uint8)
    return out


def _write_yolo_sample(img_dir: Path, lbl_dir: Path, stem: str, temporal_bgr: np.ndarray, bbox: list[int] | None) -> None:
    ok, buf = cv2.imencode(".jpg", temporal_bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 95])
    if not ok:
        return
    buf.tofile(str(img_dir / f"{stem}.jpg"))
    lbl_path = lbl_dir / f"{stem}.txt"
    if not bbox:
        lbl_path.write_text("", encoding="utf-8")
        return
    h, w = temporal_bgr.shape[:2]
    x1, y1, x2, y2 = [float(v) for v in bbox]
    x1, x2 = max(0.0, min(w, x1)), max(0.0, min(w, x2))
    y1, y2 = max(0.0, min(h, y1)), max(0.0, min(h, y2))
    bw, bh = max(1.0, x2 - x1), max(1.0, y2 - y1)
    cx, cy = (x1 + x2) * 0.5 / w, (y1 + y2) * 0.5 / h
    lbl_path.write_text(f"0 {cx:.6f} {cy:.6f} {bw / w:.6f} {bh / h:.6f}\n", encoding="utf-8")


def find_browser() -> Path:
    for p in EDGE_CANDIDATES:
        if p.is_file():
            return p
    raise FileNotFoundError("未找到本机 Edge/Chrome 浏览器，无法运行 WebGL2 采集器")


def main() -> int:
    ap = argparse.ArgumentParser(description="Harvest 70-shape water-ripple temporal dataset from 滑鼠001 (1).html")
    ap.add_argument("--html", type=str, default=str(DEFAULT_HTML))
    ap.add_argument("--out", type=str, default=str(ROOT / "train" / "temporal_dataset_v3"))
    ap.add_argument("--total", type=int, default=4000, help="目标采集样本总数（含约 9% 纯水波纹硬负样本）")
    ap.add_argument("--start-idx", type=int, default=0, help="起始索引（支持断点续采）")
    ap.add_argument("--seed", type=int, default=20261210)
    ap.add_argument("--preview-out", type=str, default="", help="可选：保存前几张带真值框的质检拼图路径")
    args = ap.parse_args()

    html_path = Path(args.html)
    if not html_path.is_file():
        raise FileNotFoundError(f"找不到模拟器 HTML：{html_path}")
    out_dir = Path(args.out)
    for sp in ("train", "val"):
        (out_dir / "images" / sp).mkdir(parents=True, exist_ok=True)
        (out_dir / "labels" / sp).mkdir(parents=True, exist_ok=True)

    reticle_bgra = None
    if DEFAULT_RETICLE.is_file():
        reticle_bgra = cv2.imdecode(np.fromfile(str(DEFAULT_RETICLE), dtype=np.uint8), cv2.IMREAD_UNCHANGED)

    raw_html = html_path.read_text(encoding="utf-8", errors="ignore")
    # 仅在内存临时副本中移除本地 SHA256 CSP 限制，允许本机回环采集脚本与 POST /sample（不改动原文件）
    import re as _re
    raw_html = _re.sub(r'<meta\s+http-equiv="Content-Security-Policy"[^>]*>', "", raw_html, count=1, flags=_re.I)
    anchor = "function R(A){n=A,n.configure(J())"
    if anchor not in raw_html:
        raise RuntimeError("HTML 中未找到预期的初始化锚点 function R(A)")
    cfg_js = json.dumps({"total": int(args.total), "startIdx": int(args.start_idx), "seed": int(args.seed) + int(args.start_idx) * 17})
    inject = (
        f"<script>window.__HARVEST_CFG__={cfg_js};\n"
        "const _log = m => fetch('/log', {method:'POST', body:String(m)}).catch(()=>{});\n"
        "const _origErr = console.error; console.error = (...a) => { _log('CERR: '+a.map(String).join(' ')); _origErr.apply(console, a); };\n"
        "window.addEventListener('error', e => _log('ERR: '+e.message+' @'+e.lineno));\n"
        "window.addEventListener('unhandledrejection', e => _log('REJ: '+String(e.reason)));\n"
        "_log('INJECT_READY');\n"
        f"{HARVEST_JS}\n</script></body>"
    )
    hooked_html = raw_html.replace(
        anchor,
        "function R(A){fetch('/log',{method:'POST',body:'R_CALLED'}).catch(()=>{});n=A,n.configure(J()),setTimeout(()=>window.__START_HARVEST__&&window.__START_HARVEST__(A),80)",
        1,
    ).replace(
        "function U(){",
        "function U(){fetch('/log',{method:'POST',body:'U_LOAD_ERROR'}).catch(()=>{});",
        1,
    )
    parts = hooked_html.rsplit("</body>", 1)
    if len(parts) != 2:
        raise RuntimeError("HTML 中未找到结束标签 </body>")
    hooked_html = parts[0] + inject + parts[1]
    html_bytes = hooked_html.encode("utf-8")

    rng = np.random.RandomState(args.seed)
    sample_lock = threading.Lock()
    shared_asm = TemporalAssembler(far_lag_ms=100.0, near_lag_ms=50.0, max_reg_width=384)
    done_evt = threading.Event()
    done_info: dict = {}
    stats = {"train_pos": 0, "train_neg": 0, "val_pos": 0, "val_neg": 0, "skipped_reg": 0, "rippled": 0, "reticled": 0}
    previews: list[np.ndarray] = []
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
            print(f"[http] GET {self.path}", flush=True)
            if self.path in ("/", "/index.html"):
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(html_bytes)))
                self.send_header("Connection", "keep-alive")
                self.end_headers()
                self.wfile.write(html_bytes)
                self.wfile.flush()
                print(f"[http] SENT {len(html_bytes)} bytes", flush=True)
            else:
                self._send_empty(404)

        def do_POST(self):
            clen = int(self.headers.get("Content-Length", "0"))
            body = self.rfile.read(clen) if clen > 0 else b""
            if self.path == "/log":
                print(f"[edge] {body.decode('utf-8', 'ignore')}", flush=True)
                self._send_empty(200)
                return
            if self.path == "/done":
                try:
                    done_info.update(json.loads(body.decode("utf-8")))
                except Exception:
                    done_info["ok"] = False
                self._send_empty(200)
                done_evt.set()
                return
            if self.path == "/sample":
                meta = json.loads(self.headers.get("X-Meta", "{}"))
                W, H = 750, 500
                if len(body) != W * H * 3:
                    self._send_empty(400)
                    return
                arr = np.frombuffer(body, dtype=np.uint8).reshape(3, H, W)
                grays = [arr[0].copy(), arr[1].copy(), arr[2].copy()]
                dt_n = float(meta.get("dt_near", 0.05))
                dt_f = float(meta.get("dt_far", 0.10))
                with sample_lock:
                    # 1) 20% 样本在原版 3/4/5 档水波纹之上叠加额外多频动态水波微扰（按实际 dt 演进）
                    if rng.rand() < 0.20:
                        grays = _apply_water_ripple_3frames(grays, rng, dts=(0.0, max(0.01, dt_f - dt_n), dt_f))
                        stats["rippled"] += 1
                    bgrs = [cv2.cvtColor(g, cv2.COLOR_GRAY2BGR) for g in grays]
                    # 2) 25% 样本叠加独立运动的真实绿色准心（常靠近或穿过真目标中心，测试像素级绿环修补抗遮挡）
                    bbox = meta.get("bbox")
                    if reticle_bgra is not None and rng.rand() < 0.25:
                        if bbox is not None and rng.rand() < 0.65:
                            bcx = 0.5 * (bbox[0] + bbox[2]) + rng.uniform(-35, 35)
                            bcy = 0.5 * (bbox[1] + bbox[3]) + rng.uniform(-35, 35)
                        else:
                            bcx, bcy = rng.uniform(60, W - 60), rng.uniform(60, H - 60)
                        rvx, rvy = rng.uniform(-180, 180), rng.uniform(-180, 180)
                        r_pts = [
                            (bcx - rvx * dt_f, bcy - rvy * dt_f),
                            (bcx - rvx * dt_n, bcy - rvy * dt_n),
                            (bcx, bcy),
                        ]
                        bgrs = [_overlay_green_reticle(b, reticle_bgra, rx, ry) for b, (rx, ry) in zip(bgrs, r_pts)]
                        stats["reticled"] += 1
                    # 3) 35% 样本模拟 UVC 采集卡 MJPG 压缩与微模糊
                    if rng.rand() < 0.35:
                        bgrs = [_degrade_capture(b, rng) for b in bgrs]

                    # 4) 复用生产级 TemporalAssembler（精确 D-061 逻辑）组装 3 通道时序灰度图
                    shared_asm.reset()
                    shared_asm.push_and_assemble(bgrs[0], 10.0 - dt_f)
                    shared_asm.push_and_assemble(bgrs[1], 10.0 - dt_n)
                    tf = shared_asm.push_and_assemble(bgrs[2], 10.0)
                    if not tf.both_valid:
                        stats["skipped_reg"] += 1
                    else:
                        split = "val" if meta.get("split") == "val" else "train"
                        is_neg = bool(meta.get("is_neg"))
                        stem = f"sim_s{meta.get('stage')}_g{meta.get('shape'):02d}_L{meta.get('level')}_{meta.get('idx'):05d}"
                        _write_yolo_sample(
                            out_dir / "images" / split,
                            out_dir / "labels" / split,
                            stem,
                            tf.temporal_bgr,
                            None if is_neg else bbox,
                        )
                        key = f"{split}_{'neg' if is_neg else 'pos'}"
                        stats[key] += 1
                        if args.preview_out and len(previews) < 6 and not is_neg and bbox is not None:
                            vis = tf.temporal_bgr.copy()
                            x1, y1, x2, y2 = [int(v) for v in bbox]
                            cv2.rectangle(vis, (x1, y1), (x2, y2), (40, 255, 80), 2)
                            cv2.putText(
                                vis,
                                f"S{meta.get('stage')}-#{meta.get('shape')} L{meta.get('level')}",
                                (10, 28),
                                cv2.FONT_HERSHEY_SIMPLEX,
                                0.8,
                                (80, 255, 140),
                                2,
                            )
                            previews.append(cv2.resize(vis, (375, 250)))
                    done_cnt = stats["train_pos"] + stats["train_neg"] + stats["val_pos"] + stats["val_neg"]
                    if done_cnt > 0 and done_cnt % 200 == 0:
                        dt_el = time.perf_counter() - t_start
                        print(
                            f"[harvest] {done_cnt}/{args.total - args.start_idx} ({done_cnt/max(dt_el,1e-3):.1f} img/s) "
                            f"train=+{stats['train_pos']}/-{stats['train_neg']} val=+{stats['val_pos']}/-{stats['val_neg']} "
                            f"rippled={stats['rippled']} reticled={stats['reticled']} skip_reg={stats['skipped_reg']}",
                            flush=True,
                        )
                self._send_empty(200)
                return
            self._send_empty(404)

    class ThreadedTCP(socketserver.ThreadingMixIn, http.server.HTTPServer):
        daemon_threads = True

    srv = ThreadedTCP(("127.0.0.1", 0), Handler)
    port = srv.server_address[1]
    srv_th = threading.Thread(target=srv.serve_forever, daemon=True)
    srv_th.start()

    browser = find_browser()
    prof_dir = Path(tempfile.mkdtemp(prefix="edge_harvest_"))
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
    print(f"[harvest] Launching {browser.name} -> {url} (target={args.total})", flush=True)
    proc = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        # 最长等待 15 分钟
        if not done_evt.wait(timeout=900.0):
            raise TimeoutError("Headless Edge 采集超时")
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

    if args.preview_out and previews:
        while len(previews) < 6:
            previews.append(np.zeros((250, 375, 3), dtype=np.uint8))
        grid = np.vstack([np.hstack(previews[:3]), np.hstack(previews[3:6])])
        ok, buf = cv2.imencode(".png", grid)
        if ok:
            Path(args.preview_out).parent.mkdir(parents=True, exist_ok=True)
            buf.tofile(args.preview_out)
            print(f"[harvest] Saved QC preview to {args.preview_out}", flush=True)

    yaml_path = out_dir / "dataset.yaml"
    if not yaml_path.exists():
        yaml_path.write_text(
            f"path: {out_dir.resolve().as_posix()}\ntrain: images/train\nval: images/val\nnames:\n  0: target\n",
            encoding="utf-8",
        )
    elapsed = time.perf_counter() - t_start
    print(f"[harvest] DONE in {elapsed:.1f}s | info={done_info} | stats={stats}", flush=True)
    return 0 if done_info.get("ok") else 1


if __name__ == "__main__":
    raise SystemExit(main())
