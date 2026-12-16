# -*- coding: utf-8 -*-
"""
Web GUI 后端服务器
1. 实时 MJPEG 视频推流 (/stream.mjpg)，待机预览最多 15FPS，游戏阶段跟随算法输出
2. 窗口列表与窗口选择 API (/api/windows, /api/bind)
3. 遥测状态 API (/api/status)
4. 小游戏会话日志记录与导出 API (/api/logs, /api/logs/download)
   - 检测到小游戏激活(ACTIVE)时自动创建会话日志并记录游戏 ROI 范围
   - 过程中记录每一帧的序号、时间戳、识别预测中心坐标、差分坐标、置信度等
   - 小游戏结束(返回IDLE)时自动归档，支持网页一键导出 CSV / JSON 文件
5. 现代化深色主题仪表盘网页 (/)
"""

import os
import re
import sys
import json
import random
import time
import datetime
import threading
import copy
from http.server import HTTPServer, ThreadingHTTPServer, BaseHTTPRequestHandler
from urllib.parse import urlparse, parse_qs
import cv2
import numpy as np

# 添加项目根路径
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from tracker.window_capture import ThreadedWindowCapture, WindowInfo, list_windows
from tracker.shared_frame_source import get_last_open_error, open_frame_source
from tracker.state_machine import LieDetectorStateMachine, DetectorState, StateMachineResult
from tools.preview_hud import draw_hud, draw_minimized_placeholder
from tools.input_controller import SettingsManager, MouseFollower, simulate_hotkey, ensure_default_desktop
from tools.override_client import OverrideClient
from tools.remote_override import RemoteOverrideController
from tools.ring_buffer_recorder import FrameRingBufferRecorder
from tools.motion_telemetry import SessionJSONLWriter, SCHEMA_VERSION as MOTION_SCHEMA_VERSION, summarize
from tools.runtime_identity import runtime_identity
from tools.yolo_preview import candidate_snapshot, draw_yolo_candidates
from tools.local_model import LocalModelSelection, MissingModelDetector
from tools.identity_model import IdentityModelSelection, MissingIdentityModel
from tracker.yolo_motion_tracker import YoloMotionTracker
from tracker.temporal_yolo_tracker import TemporalYoloTracker, is_temporal_detector
from tracker.result_dialog_detector import ResultDialogDetector

APP_VERSION = "yolo-identity-v2-cpu3-startup-v2.7 / web-cpu2 / private-paths-v1"
BUILD_TIME = "2026-10-22 (Asia/Shanghai)"

class SessionLogger:
    """管理小游戏运行期间的跟踪日志记录与导出。"""
    def __init__(self, max_history=30, runtime=None, motion_log_dir=None, motion_log_enabled=True):
        self.runtime = copy.deepcopy(runtime or {})
        self.lock = threading.Lock()
        self.max_history = max_history
        self.current_session = None
        self.completed_sessions = []
        self.session_counter = 0
        # 阶段 A：逐帧链路埋点的增量 JSONL 输出（与内存会话并行，互不影响）。
        self.motion_log_dir = motion_log_dir
        self.motion_log_enabled = bool(motion_log_enabled)
        self.motion_writer = None
        self.motion_log_path = None

    @staticmethod
    def compute_roi_corners(roi):
        """
        根据 [x, y, w, h] 计算四个角点坐标（全局坐标系：图像左上角为 0,0，向下为正）：
        - bottom_left (左下角): [x, y + h]
        - top_left (左上角): [x, y]
        - top_right (右上角): [x + w, y]
        - bottom_right (右下角): [x + w, y + h]
        """
        if not roi or len(roi) != 4:
            return None
        x, y, w, h = roi
        return {
            "bottom_left": [int(x), int(y + h)],
            "top_left": [int(x), int(y)],
            "top_right": [int(x + w), int(y)],
            "bottom_right": [int(x + w), int(y + h)]
        }

    def start_session(self, target_title: str, dialog_roi: tuple[int, int, int, int] | None, target_shape: str):
        with self.lock:
            self.session_counter += 1
            now_dt = datetime.datetime.now()
            session_id = f"session_{now_dt.strftime('%Y%m%d_%H%M%S')}_{self.session_counter}"
            init_roi = list(dialog_roi) if dialog_roi else None
            self.current_session = {
                "log_schema_version": MOTION_SCHEMA_VERSION,
                "algorithm_version": self.runtime.get("algorithm_version", "unknown"),
                "runtime": copy.deepcopy(self.runtime),
                "id": session_id,
                "target_title": target_title,
                "start_time": now_dt.strftime("%Y-%m-%d %H:%M:%S.%f")[:-3],
                "end_time": None,
                "duration_sec": 0.0,
                "coordinate_system": "Origin (0,0) is at dialog_roi bottom-left corner. target_x goes right (+), target_y goes up (+). Four corners are recorded in dialog_roi_corners.",
                "initial_roi": init_roi,
                "initial_roi_corners": self.compute_roi_corners(init_roi),
                "target_shape": target_shape,
                "total_frames": 0,
                "false_lock_events": [],
                "initial_target_coverage": None,
                "model_missing_target_suspected": False,
                "warnings": [],
                "frames": []
            }
            self.motion_log_path = None
            if self.motion_log_enabled and self.motion_log_dir:
                try:
                    self.motion_writer = SessionJSONLWriter(self.motion_log_dir, prefix=session_id)
                    self.motion_log_path = self.motion_writer.path
                    header = {k: v for k, v in self.current_session.items() if k != "frames"}
                    header["record_type"] = "session_header"
                    header["coordinate_note"] = (
                        "motion.target_point / motion.cursor_point 为物理虚拟桌面屏幕坐标(px)；"
                        "capture_to_result_ms=采集→目标提交，submit_to_cursor_ms 见会话尾部汇总。"
                    )
                    self.motion_writer.write(header)
                except Exception as exc:
                    print(f"[SessionLogger] 链路日志初始化失败，已跳过写盘（不影响识别与控制）: {exc}")
                    self.motion_writer = None
            return session_id

    def record_false_lock(self, event_data: dict):
        """记录一次人为误锁扰动事件到当前会话元数据中。"""
        with self.lock:
            if self.current_session is not None:
                if "false_lock_events" not in self.current_session:
                    self.current_session["false_lock_events"] = []
                self.current_session["false_lock_events"].append(copy.deepcopy(event_data))

    def log_frame(self, frame_idx: int, timestamp: float, dialog_roi, track_result, tracking_diagnostics=None, is_false_lock: bool = False, false_lock_phase: str = "NONE", motion=None):
        with self.lock:
            if not self.current_session:
                return
            coverage = (tracking_diagnostics or {}).get('startup_info', {}).get('initial_target_coverage')
            if coverage:
                self.current_session['initial_target_coverage'] = copy.deepcopy(coverage)
                suspected = bool(coverage.get('model_missing_target_suspected'))
                self.current_session['model_missing_target_suspected'] = suspected
                self.current_session['warnings'] = ['initial_white_target_unmatched_by_yolo'] if suspected else []
            global_pred_x, global_pred_y = None, None
            global_diff_x, global_diff_y = None, None
            conf = 0.0
            initialized = False
            if track_result:
                initialized = track_result.initialized
                conf = round(float(track_result.confidence), 3)
                if initialized:
                    global_pred_x = round(float(track_result.x), 2)
                    global_pred_y = round(float(track_result.y), 2)
                if track_result.diff_x > 0 and track_result.diff_y > 0:
                    global_diff_x = round(float(track_result.diff_x), 2)
                    global_diff_y = round(float(track_result.diff_y), 2)
            
            roi_list = list(dialog_roi) if dialog_roi else None
            # 如果开始时还没拿到 ROI，这里补充记录
            if not self.current_session["initial_roi"] and roi_list:
                self.current_session["initial_roi"] = roi_list
                self.current_session["initial_roi_corners"] = self.compute_roi_corners(roi_list)

            # 参考 ROI（当前帧 ROI 优先，缺失则使用 initial_roi）
            ref_roi = roi_list if roi_list else self.current_session.get("initial_roi")
            corners = self.compute_roi_corners(ref_roi)

            # 计算以蓝框最左下角为原点 (0, 0) 的相对坐标：
            # 零点坐标 (bl_x, bl_y) = (bx, by + bh)
            # local_x = global_x - bx (向右为正)
            # local_y = (by + bh) - global_y (向上为正)
            target_x, target_y = None, None
            diff_x, diff_y = None, None
            if ref_roi:
                bx, by, bw, bh = ref_roi
                bl_x = bx
                bl_y = by + bh
                if global_pred_x is not None and global_pred_y is not None:
                    target_x = round(global_pred_x - bl_x, 2)
                    target_y = round(bl_y - global_pred_y, 2)
                if global_diff_x is not None and global_diff_y is not None:
                    diff_x = round(global_diff_x - bl_x, 2)
                    diff_y = round(bl_y - global_diff_y, 2)

            record = {
                "tracking_diagnostics": copy.deepcopy(tracking_diagnostics or {}),
                "frame_idx": frame_idx,
                "time_offset_sec": round(timestamp, 3),
                "dialog_roi": roi_list,
                "dialog_roi_corners": corners,
                "target_x": target_x,
                "target_y": target_y,
                "diff_x": diff_x,
                "diff_y": diff_y,
                "global_target_x": global_pred_x,
                "global_target_y": global_pred_y,
                "global_diff_x": global_diff_x,
                "global_diff_y": global_diff_y,
                "confidence": conf,
                "initialized": initialized,
                "injected_false_lock": bool(is_false_lock),
                "false_lock_phase": str(false_lock_phase),
                "motion": copy.deepcopy(motion) if motion else None
            }
            self.current_session["frames"].append(record)
            self.current_session["total_frames"] = len(self.current_session["frames"])
            writer = self.motion_writer

        # 写盘放在会话锁外，避免磁盘 flush 阻塞识别线程与日志导出。
        if writer is not None:
            try:
                writer.write(record)
            except Exception as exc:
                print(f"[SessionLogger] 链路日志写盘失败（已跳过本帧）: {exc}")

    def end_session(self):
        with self.lock:
            if not self.current_session:
                return None
            sess = self.current_session
            now_dt = datetime.datetime.now()
            sess["end_time"] = now_dt.strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
            if sess["frames"]:
                sess["duration_sec"] = sess["frames"][-1]["time_offset_sec"]
            self.completed_sessions.insert(0, sess)
            if len(self.completed_sessions) > self.max_history:
                self.completed_sessions.pop()
            self.current_session = None
            writer = self.motion_writer
            self.motion_writer = None
            log_path = self.motion_log_path

        if writer is not None:
            motions = [f.get("motion") for f in sess["frames"] if f.get("motion")]
            footer = {
                "record_type": "session_footer",
                "id": sess["id"],
                "end_time": sess["end_time"],
                "duration_sec": sess["duration_sec"],
                "total_frames": sess["total_frames"],
                "frames_with_target": sum(1 for m in motions if m.get("target_point")),
                "latency_ms": {
                    "capture_to_result": summarize(m.get("capture_to_result_ms") for m in motions),
                    "infer": summarize(m.get("infer_ms") for m in motions),
                },
                "baseline_unified_monitor": {
                    "note": "对方 RTX2060+DirectML 标杆，仅作对照，非本项目实测",
                    "capture_to_result_p50": 36.6,
                    "capture_to_result_p95": 49.1,
                    "infer_mean": 24.6,
                },
            }
            try:
                writer.write(footer)
                writer.close()
                sess["motion_log_path"] = log_path
                print(f"[SessionLogger] 链路日志已保存: {log_path}")
            except Exception as exc:
                print(f"[SessionLogger] 链路日志收尾失败: {exc}")
        return sess

    def get_sessions_summary(self):
        with self.lock:
            summary = []
            if self.current_session:
                s = self.current_session
                summary.append({
                    "id": s["id"],
                    "status": "RECORDING",
                    "start_time": s["start_time"],
                    "target_title": s["target_title"],
                    "initial_roi": s["initial_roi"],
                    "total_frames": len(s["frames"]),
                    "duration_sec": s["frames"][-1]["time_offset_sec"] if s["frames"] else 0.0
                })
            for s in self.completed_sessions:
                summary.append({
                    "id": s["id"],
                    "status": "COMPLETED",
                    "start_time": s["start_time"],
                    "target_title": s["target_title"],
                    "initial_roi": s["initial_roi"],
                    "total_frames": s["total_frames"],
                    "duration_sec": s["duration_sec"]
                })
            return summary

    def get_session(self, session_id: str):
        with self.lock:
            if self.current_session and self.current_session["id"] == session_id:
                return self.current_session
            for s in self.completed_sessions:
                if s["id"] == session_id:
                    return s
            return None

    def export_csv(self, session_id: str) -> str | None:
        sess = self.get_session(session_id)
        if not sess:
            return None
        lines = []
        lines.append(f"# Algorithm Version: {sess.get('algorithm_version', 'unknown')}")
        lines.append("# Runtime: " + json.dumps(sess.get('runtime', {}), ensure_ascii=False, sort_keys=True))
        lines.append(f"# Session ID: {sess['id']}")
        lines.append(f"# Target Window: {sess['target_title']}")
        lines.append(f"# Start Time: {sess['start_time']}")
        lines.append(f"# End Time: {sess['end_time']}")
        roi_str = f"[{','.join(map(str, sess['initial_roi']))}]" if sess.get('initial_roi') else "None"
        lines.append(f"# Initial Mini-game Arena ROI [x,y,w,h]: {roi_str}")
        init_corners = sess.get("initial_roi_corners")
        if init_corners:
            lines.append(f"# Initial ROI Corners: BL={init_corners['bottom_left']}, TL={init_corners['top_left']}, TR={init_corners['top_right']}, BR={init_corners['bottom_right']}")
        lines.append(f"# Target Shape: {sess.get('target_shape', 'Unknown')}")
        lines.append(f"# Total Recorded Frames: {sess['total_frames']}")
        lines.append("# Coordinate System: target_x/target_y are relative to dialog_roi bottom-left corner (0,0), X right (+), Y up (+).")
        lines.append("")
        # CSV 表头
        lines.append("frame_idx,time_offset_sec,roi_x,roi_y,roi_w,roi_h,roi_bl_x,roi_bl_y,roi_tl_x,roi_tl_y,roi_tr_x,roi_tr_y,roi_br_x,roi_br_y,target_x,target_y,diff_x,diff_y,global_target_x,global_target_y,confidence,initialized,injected_false_lock,false_lock_phase")
        for f in sess["frames"]:
            roi = f.get("dialog_roi") or ["", "", "", ""]
            rx, ry, rw, rh = roi if len(roi) == 4 else ("", "", "", "")
            corners = f.get("dialog_roi_corners") or {}
            bl = corners.get("bottom_left", ["", ""])
            tl = corners.get("top_left", ["", ""])
            tr = corners.get("top_right", ["", ""])
            br = corners.get("bottom_right", ["", ""])
            
            tx = f["target_x"] if f["target_x"] is not None else ""
            ty = f["target_y"] if f["target_y"] is not None else ""
            dx = f["diff_x"] if f["diff_x"] is not None else ""
            dy = f["diff_y"] if f["diff_y"] is not None else ""
            gtx = f.get("global_target_x") if f.get("global_target_x") is not None else ""
            gty = f.get("global_target_y") if f.get("global_target_y") is not None else ""
            fl_flag = int(bool(f.get("injected_false_lock", False)))
            fl_phase = f.get("false_lock_phase", "NONE")
            
            lines.append(
                f"{f['frame_idx']},{f['time_offset_sec']},{rx},{ry},{rw},{rh},"
                f"{bl[0]},{bl[1]},{tl[0]},{tl[1]},{tr[0]},{tr[1]},{br[0]},{br[1]},"
                f"{tx},{ty},{dx},{dy},{gtx},{gty},{f['confidence']},{int(f['initialized'])},{fl_flag},{fl_phase}"
            )
        return "\n".join(lines)


class GlobalWebEngine:
    def __init__(self, target_fps=60.0):
        # Configure once, before capture/encoder workers start. OpenCV's setting
        # is process-wide: never toggle it concurrently on IDLE/ACTIVE changes.
        # The detector already respects this explicit override on model changes.
        # One thread saved more idle CPU but regressed measured ACTIVE latency.
        cv_threads = int(os.environ.get('LIE_OPENCV_THREADS', '4'))
        if cv_threads < 0:
            raise ValueError('LIE_OPENCV_THREADS must be zero or a positive integer')
        cv2.setNumThreads(cv_threads)
        self.lock = threading.Lock()
        self.target_hwnd = None
        self.target_title = ""
        self.capturer = None
        self.model_selection = LocalModelSelection()
        self.identity_selection = IdentityModelSelection()
        self.state_machine = self._make_state_machine()
        self.runtime = runtime_identity(self.state_machine.tracker)
        self.runtime['model_selection'] = self.model_selection.snapshot()
        self.runtime['identity_model'] = self.identity_selection.snapshot()
        self.settings_manager = SettingsManager()
        motion_log_dir = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'outputs', 'sessions')
        self.logger = SessionLogger(
            runtime=self.runtime,
            motion_log_dir=motion_log_dir,
            motion_log_enabled=bool(self.settings_manager.get('motion_session_log_enabled', True)),
        )
        self.mouse_follower = MouseFollower(self.settings_manager)
        # ---- 双机模式（D-055）：通用共享内存画面输出取图 + 通用外部接管通道（24910） ----
        # 惰性创建：只有真正进入 ACTIVE 才连 override_server，避免待机时白连。
        self.remote_client = None
        self.remote_controller = None
        self.remote_error = None
        self._remote_session_active = False
        self._remote_last_click_pos = None
        # 测谎结束结算弹窗识别与拟人按 ESC 关闭状态机（纯非阻塞）
        self.result_dialog_detector = ResultDialogDetector()
        self._result_wait_until = 0.0
        self._result_esc_due = 0.0
        self._result_esc_sent = 0
        self._result_hit_streak = 0
        self._result_miss_streak = 0
        self._result_last_check = 0.0
        self._result_last_kind = ""
        self._result_rng = random.Random()
        self.ring_recorder = FrameRingBufferRecorder(
            enabled=self._is_builtin_recorder_enabled(),
            buffer_seconds=float(self.settings_manager.get("replay_buffer_seconds", 19.0)),
            post_roll_s=float(self.settings_manager.get("replay_post_roll_s", 0.45)),
            max_keep=int(self.settings_manager.get("replay_max_keep", 20)),
        )
        self.running = True
        self.target_fps = float(target_fps)
        self.frame_interval = 1.0 / self.target_fps if self.target_fps > 0 else 0.0
        
        # 遥测指标
        self.fps = 0.0
        self.processing_fps = 0.0
        self.preview_fps = 0.0
        self.idle_preview_interval = 1.0 / 15.0
        self._next_idle_preview_at = 0.0
        self._last_render_state = None
        self.state_name = "IDLE"
        self.target_shape = "None"
        self.detected_box = None
        self.predicted_center = None
        self.diff_center = None
        self.session_frames = 0
        self.is_capturing = False
        self.capture_mode = "IDLE"
        
        # 人为随机误锁测试控制 (自定义持续时间 t 与偏离距离 l 扰动测试)
        self.false_lock_active = False
        self.false_lock_trigger_time = 0.0
        self.false_lock_duration = 1.0
        self.false_lock_distance = 200.0
        self.false_lock_target_distance = 200.0
        self.false_lock_direction_deg = 0.0
        self.false_lock_pos = None  # (global_x, global_y)
        self.false_lock_local = None  # (arena_x, arena_y)
        self.false_lock_release_time = 0.0
        
        # 当前编码后的最新 JPEG 缓存帧与版本序列号
        self.latest_jpeg = None
        self.frame_seq = 0
        self.frame_condition = threading.Condition()
        
        # 异步推流待编码渲染数据与事件 (解耦主算法循环与 HUD 绘制)
        self.pending_render_data = None
        self.pending_render_event = threading.Event()
        self.streamer_count = 0
        self._cached_blank_jpeg = None
        self._cached_blank_text = None
        
        # 启动后台主算法处理线程与后台 JPEG 编码推流线程
        self.worker_thread = threading.Thread(target=self._process_loop, daemon=True, name="AlgorithmWorker")
        self.worker_thread.start()
        
        self.encoder_thread = threading.Thread(target=self._encoder_loop, daemon=True, name="JpegEncoderWorker")
        self.encoder_thread.start()

    def _is_builtin_recorder_enabled(self) -> bool:
        enabled = bool(self.settings_manager.get("replay_record_enabled", True))
        mode = str(self.settings_manager.get("replay_record_mode", "builtin") or "builtin").strip().lower()
        return enabled and mode != "hotkey"

    def _sync_ring_recorder_settings(self) -> None:
        self.ring_recorder.configure(
            enabled=self._is_builtin_recorder_enabled(),
            buffer_seconds=float(self.settings_manager.get("replay_buffer_seconds", 19.0)),
            post_roll_s=float(self.settings_manager.get("replay_post_roll_s", 0.45)),
            max_keep=int(self.settings_manager.get("replay_max_keep", 20)),
        )

    def _make_state_machine(self, detector=None, identity_model=None):
        detector = detector if detector is not None else self.model_selection.detector or MissingModelDetector()
        identity_model = identity_model if identity_model is not None else self.identity_selection.model or MissingIdentityModel()
        req_algo = str(os.environ.get("MINIGAME_TRACKER", "") or "").strip().lower()
        use_temporal = req_algo.startswith("temporal") or is_temporal_detector(detector)
        if use_temporal:
            return LieDetectorStateMachine(
                enable_dialog_sentinel=True,
                tracker_factory=lambda config=None: TemporalYoloTracker(config, detector=detector),
            )
        return LieDetectorStateMachine(enable_dialog_sentinel=True,
            tracker_factory=lambda config=None: YoloMotionTracker(config,detector=detector,identity_model=identity_model))

    def request_identity_reload(self):
        with self.lock:
            if self.state_machine.state in (DetectorState.ACTIVE, DetectorState.COUNTDOWN):
                raise RuntimeError('小游戏进行中或准备中不能重载身份权重，请结束后重试。')
            return self.identity_selection.request_reload()

    def request_identity_model(self, path=None):
        with self.lock:
            if self.state_machine.state in (DetectorState.ACTIVE, DetectorState.COUNTDOWN):
                raise RuntimeError('小游戏进行中或准备中不能更换身份权重，请结束后选择。')
            if path is None:
                return self.identity_selection.begin_pick()
            return self.identity_selection.request_path(path)

    def _apply_identity_request(self):
        path = self.identity_selection.take_request()
        if not path:
            return False
        try:
            if self.state_machine.state in (DetectorState.ACTIVE, DetectorState.COUNTDOWN):
                raise RuntimeError('小游戏已经开始，未更换身份权重；请结束后重试。')
            identity_model = self.identity_selection.prepare(path)
            state_machine = self._make_state_machine(identity_model=identity_model)
            runtime = runtime_identity(state_machine.tracker)
            if 'server_address' in self.runtime:
                runtime['server_address'] = self.runtime['server_address']
            with self.lock:
                self.identity_selection.commit(identity_model)
                runtime['identity_model'] = self.identity_selection.snapshot()
                runtime['model_selection'] = self.model_selection.snapshot()
                self.state_machine = state_machine
                self.runtime = runtime
                with self.logger.lock:
                    self.logger.runtime = copy.deepcopy(runtime)
                self.state_name = 'IDLE'; self.target_shape = 'None'; self.session_frames = 0
                self.detected_box = self.predicted_center = self.diff_center = None
                self.false_lock_active = False; self.false_lock_pos = self.false_lock_local = None
                self.pending_render_data = None; self.latest_jpeg = None
            return True
        except Exception as exc:
            # Retain an already loaded valid model after a failed explicit retry.
            self.identity_selection.fail(exc)
            return False

    def request_model(self, path=None):
        with self.lock:
            if self.state_machine.state in (DetectorState.ACTIVE,DetectorState.COUNTDOWN):
                raise RuntimeError('小游戏进行中或准备中不能更换模型，请结束后再选择。')
            if path is None:self.model_selection.begin_pick()
            else:self.model_selection.request_path(path)

    def _apply_model_request(self):
        # Only AlgorithmWorker calls this, between frames. HTTP/file-dialog
        # threads never swap a tracker or mutate an active session's identity.
        path=self.model_selection.take_request()
        if not path:return False
        try:
            if self.state_machine.state in (DetectorState.ACTIVE,DetectorState.COUNTDOWN):
                raise RuntimeError('选择期间小游戏已经开始，未更换模型；请结束后重试。')
            detector=self.model_selection.prepare(path)
            state_machine=self._make_state_machine(detector)
            runtime=runtime_identity(state_machine.tracker)
            if 'server_address' in self.runtime:runtime['server_address']=self.runtime['server_address']
            with self.lock:
                self.model_selection.commit(detector)
                runtime['model_selection']=self.model_selection.snapshot()
                runtime['identity_model']=self.identity_selection.snapshot()
                self.state_machine=state_machine
                self.runtime=runtime
                with self.logger.lock:self.logger.runtime=copy.deepcopy(runtime)
                self.state_name='IDLE';self.target_shape='None';self.session_frames=0
                self.detected_box=self.predicted_center=self.diff_center=None
                self.false_lock_active=False;self.false_lock_pos=self.false_lock_local=None
                self.pending_render_data=None;self.latest_jpeg=None
            print('Loaded model identity: '+json.dumps(runtime,ensure_ascii=False),flush=True)
            return True
        except Exception as exc:
            self.model_selection.fail(exc)
            return False

    def add_streamer(self):
        with self.lock:
            self.streamer_count += 1

    def remove_streamer(self):
        with self.lock:
            self.streamer_count = max(0, self.streamer_count - 1)

    def _queue_preview(self, frame, result, title, fps, capture_mode, false_lock_info=None, now=None):
        """One shared preview budget; never throttle capture or algorithm updates."""
        now = time.perf_counter() if now is None else now
        state = result.state if result is not None else None
        with self.lock:
            if self.streamer_count <= 0 or self.pending_render_data is not None:
                return False
            if (state == DetectorState.IDLE and self._last_render_state == state and
                    now < self._next_idle_preview_at):
                return False
            self.pending_render_data = (frame, result, title, fps, capture_mode, false_lock_info)
            if state == DetectorState.IDLE:
                deadline = (self._next_idle_preview_at + self.idle_preview_interval
                            if self._last_render_state == state else now + self.idle_preview_interval)
                self._next_idle_preview_at = deadline if deadline > now else now + self.idle_preview_interval
            self._last_render_state = state
            self.pending_render_event.set()
            return True

    def _encoder_loop(self):
        """独立后台 JPEG 编码线程：包含 HUD 渲染与推流，与算法主循环完全解耦。"""
        ensure_default_desktop()
        fps_timer = time.perf_counter()
        fps_frames = 0
        while self.running:
            # 等待新帧渲染请求到达，最长等待 50ms
            if not self.pending_render_event.wait(timeout=0.05):
                continue
            self.pending_render_event.clear()
            
            with self.lock:
                streamers = self.streamer_count
                data = self.pending_render_data
                self.pending_render_data = None

            # 当没有客户端打开网页流时，完全跳过 HUD 渲染和 JPEG 编码，CPU 占用降为 0
            if streamers <= 0:
                continue
            
            if data is None:
                continue

            frame_to_render, sm_res, cur_title, cur_fps, capture_mode, fl_info = data
            
            try:
                # 绘制 HUD 图层 (若 sm_res 为 None 说明是占位图或特殊帧)
                if sm_res is None:
                    hud_frame = frame_to_render
                else:
                    hud_frame = draw_hud(frame_to_render, sm_res, cur_title, cur_fps, capture_mode=capture_mode, false_lock_info=fl_info)
                    preview = getattr(sm_res, 'yolo_preview', None)
                    if sm_res.state == DetectorState.ACTIVE and preview is not None:
                        draw_yolo_candidates(
                            hud_frame, preview,
                            show_boxes=self.settings_manager.get('show_detection_boxes', True),
                            show_decoys=self.settings_manager.get('show_decoy_boxes', True))

                # 优化 Web 端预览分辨率至 720p（1280x720），画质细腻清晰同时编码量骤降 60%
                h_f, w_f = hud_frame.shape[:2]
                target_w, target_h = 1280, 720
                if w_f > target_w or h_f > target_h:
                    scale = min(target_w / w_f, target_h / h_f)
                    preview_frame = cv2.resize(
                        hud_frame,
                        (int(w_f * scale), int(h_f * scale)),
                        interpolation=cv2.INTER_LINEAR
                    )
                else:
                    preview_frame = hud_frame

                # 快速高质量 JPEG 编码 (65% 质量，耗时仅 3~5ms)
                _, jpeg = cv2.imencode('.jpg', preview_frame, [int(cv2.IMWRITE_JPEG_QUALITY), 65])
                jpeg_bytes = jpeg.tobytes()
                
                with self.frame_condition:
                    self.latest_jpeg = jpeg_bytes
                    self.frame_seq += 1
                    self.frame_condition.notify_all()
                fps_frames += 1
                elapsed = time.perf_counter() - fps_timer
                if elapsed >= 0.5:
                    self.preview_fps = fps_frames / elapsed
                    fps_frames = 0
                    fps_timer = time.perf_counter()
            except Exception:
                pass

    # ---------------- 双机模式（D-055）：通用共享内存画面输出 + 通用外部接管 ----------------
    def _remote_cursor_template(self) -> list[np.ndarray]:
        """读一个或多个光标模板（支持单文件、; / , / 换行分隔多路径，或文件夹自动扫描 png/jpg/bmp）。

        保持 np.fromfile + cv2.imdecode 中文路径安全读取；使用 IMREAD_UNCHANGED 以同时兼容
        普通 3 通道截图（BGR）和带透明通道的 4 通道掩码指针 PNG（BGRA）。
        """
        raw = str(self.settings_manager.get("remote_cursor_template", "") or "").strip()
        if not raw:
            return []
        root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        exts = (".png", ".jpg", ".jpeg", ".bmp")
        file_paths: list[str] = []
        seen: set[str] = set()

        def _add_file(fp: str) -> None:
            norm = os.path.normcase(os.path.abspath(fp))
            if norm not in seen:
                seen.add(norm)
                file_paths.append(fp)

        tokens = [t.strip().strip('"').strip("'") for t in re.split(r"[;,\r\n]+", raw)]
        for token in tokens:
            if not token:
                continue
            path = token
            if not os.path.isabs(path):
                cand = os.path.join(root, path)
                if os.path.exists(cand):
                    path = cand
            if os.path.isdir(path):
                try:
                    names = sorted(os.listdir(path))
                except OSError as exc:
                    print(f"[remote] 扫描光标模板目录失败：{path} ({exc})", flush=True)
                    continue
                for name in names:
                    if name.lower().endswith(exts):
                        fp = os.path.join(path, name)
                        if os.path.isfile(fp):
                            _add_file(fp)
            elif os.path.isfile(path):
                _add_file(path)
            else:
                print(f"[remote] 光标模板路径不存在：{token}", flush=True)

        templates: list[np.ndarray] = []
        for fp in file_paths:
            try:
                data = np.fromfile(fp, dtype=np.uint8)
                img = cv2.imdecode(data, cv2.IMREAD_UNCHANGED)
                if img is not None and img.size:
                    templates.append(img)
            except Exception as exc:
                print(f"[remote] 读取光标模板失败：{fp} ({exc})", flush=True)
        return templates

    def _ensure_remote_controller(self):
        """惰性建立接管通道与控制器；失败只记错误，不打断主循环。"""
        if self.remote_controller is not None and self.remote_client is not None:
            return self.remote_controller
        if self.capturer is None:
            return None
        host = str(self.settings_manager.get("remote_override_host", "127.0.0.1"))
        port = int(self.settings_manager.get("remote_override_port", 24910))
        client = OverrideClient(
            host=host,
            port=port,
            ttl_ms=int(self.settings_manager.get("remote_override_ttl_ms", 2000)),
            heartbeat_ms=int(self.settings_manager.get("remote_override_heartbeat_ms", 500)),
            noreply=True,
        )
        try:
            client.connect()
        except Exception as exc:
            self.remote_error = f"连接接管通道 {host}:{port} 失败：{exc}"
            print(f"[remote] {self.remote_error}", flush=True)
            return None
        templates = self._remote_cursor_template()
        # 不再全局强塞 hotspot=(3,3)：由 RemoteOverrideController 按每张模板自动判定
        # （方形对称准心如 38x38 Mobile_cursor_17.png 自动取中心 (19,19)，非对称手掌自动取指尖 (3,3)）
        self.remote_client = client
        self.remote_controller = RemoteOverrideController(
            client,
            self.capturer,
            template=templates or None,
            locate_conf=float(self.settings_manager.get("remote_locate_conf", 0.75)),
            damping=float(self.settings_manager.get("remote_damping", 0.72)),
            max_step_px=float(self.settings_manager.get("remote_max_step_px", 90.0)),
            settle_px=float(self.settings_manager.get("remote_settle_px", 5.0)),
            settle_delay_s=float(self.settings_manager.get("remote_settle_delay_s", 0.100)),
            initial_gain=float(self.settings_manager.get("remote_initial_gain", 1.0)),
            feedforward_lead_s=float(self.settings_manager.get("remote_feedforward_lead_s", 0.078)),
            output_hz=float(self.settings_manager.get("remote_output_hz", 100.0)),
            vision_period_s=float(self.settings_manager.get("remote_vision_period_s", 0.025)),
            hardware_latency_s=float(self.settings_manager.get("remote_hardware_latency_s", 0.100)),
            kp=float(self.settings_manager.get("remote_kp", 9.0)),
            vel_tau_s=float(self.settings_manager.get("remote_vel_tau_s", 0.024)),
            max_speed_px_s=float(self.settings_manager.get("remote_max_speed_px_s", 950.0)),
            max_micro_step_cnt=int(self.settings_manager.get("remote_max_micro_step_cnt", 10)),
            drift_corr_gain=float(self.settings_manager.get("remote_drift_corr_gain", 0.32)),
            hold_enter_px=float(self.settings_manager.get("remote_hold_enter_px", 8.0)),
            hold_exit_px=float(self.settings_manager.get("remote_hold_exit_px", 14.0)),
            target_smooth_s=float(self.settings_manager.get("remote_target_smooth_s", 0.022)),
            arc_max_ratio=float(self.settings_manager.get("remote_arc_max_ratio", 0.025)),
            one_euro_enabled=bool(self.settings_manager.get("remote_one_euro_enabled", True)),
            one_euro_min_cutoff=float(self.settings_manager.get("remote_one_euro_min_cutoff", 1.6)),
            one_euro_beta=float(self.settings_manager.get("remote_one_euro_beta", 0.18)),
            one_euro_d_cutoff=float(self.settings_manager.get("remote_one_euro_d_cutoff", 1.2)),
            hold_deadband_enabled=bool(self.settings_manager.get("remote_hold_deadband_enabled", True)),
            hold_deadband_enter_px=float(self.settings_manager.get("remote_hold_deadband_enter_px", 3.5)),
            hold_deadband_exit_px=float(self.settings_manager.get("remote_hold_deadband_exit_px", 5.0)),
            hold_deadband_reenter_px=float(self.settings_manager.get("remote_hold_deadband_reenter_px", 2.0)),
            hold_deadband_exit_ticks=int(self.settings_manager.get("remote_hold_deadband_exit_ticks", 3)),
            hold_deadband_max_speed_px_s=float(self.settings_manager.get("remote_hold_deadband_max_speed_px_s", 35.0)),
            hold_axis_deadband_max_speed_px_s=float(self.settings_manager.get("remote_hold_axis_deadband_max_speed_px_s", 22.0)),
            vision_jump_gating_enabled=bool(self.settings_manager.get("remote_vision_jump_gating_enabled", True)),
            vision_jump_max_px=float(self.settings_manager.get("remote_vision_jump_max_px", 150.0)),
            vision_max_obs_age_ms=float(self.settings_manager.get("remote_vision_max_obs_age_ms", 350.0)),
            vision_reanchor_frames=int(self.settings_manager.get("remote_vision_reanchor_frames", 2)),
            vision_suspicious_reanchor_frames=int(self.settings_manager.get("remote_vision_suspicious_reanchor_frames", 3)),
            human_pursuit_enabled=bool(self.settings_manager.get("remote_human_pursuit_enabled", True)),
            human_aim_drift_px=float(self.settings_manager.get("remote_human_aim_drift_px", 5.0)),
            human_reversal_lag_s=float(self.settings_manager.get("remote_human_reversal_lag_s", 0.055)),
            human_cadence_jitter=float(self.settings_manager.get("remote_human_cadence_jitter", 0.16)),
            human_pause_enabled=bool(
                self.settings_manager.get(
                    "remote_human_pause_enabled",
                    self.settings_manager.get("mouse_pause_enabled", True),
                )
            ),
            human_pause_rate_hz=float(
                self.settings_manager.get(
                    "remote_human_pause_rate_hz",
                    self.settings_manager.get("mouse_pause_rate_hz", 0.40),
                )
            ),
            human_pause_ms=float(
                self.settings_manager.get(
                    "remote_human_pause_ms",
                    self.settings_manager.get("mouse_pause_ms", 55.0),
                )
            ),
            human_pause_max_err_px=float(
                self.settings_manager.get(
                    "remote_human_pause_max_err_px",
                    self.settings_manager.get("mouse_pause_max_err_px", 24.0),
                )
            ),
            human_startup_ramp_s=float(self.settings_manager.get("remote_human_startup_ramp_s", 0.095)),
            human_overshoot_px=float(self.settings_manager.get("remote_human_overshoot_px", 6.5)),
            human_tremor_ratio=float(self.settings_manager.get("remote_human_tremor_ratio", 0.022)),
        )
        self.remote_error = None
        tpl_info = f"{len(templates)}张 {[tuple(t.shape) for t in templates]}" if templates else "None"
        print(
            f"[remote] 接管通道已连接 {host}:{port} tpl={tpl_info} "
            f"out={self.remote_controller.output_hz:.0f}Hz smith_lat={self.remote_controller.hardware_latency_s*1000:.0f}ms "
            f"kp={self.remote_controller.kp:.1f} tau={self.remote_controller.vel_tau_s*1000:.0f}ms "
            f"gain0={self.remote_controller._gain_x:.2f} lead={self.remote_controller.feedforward_lead_s*1000:.0f}ms",
            flush=True,
        )
        return self.remote_controller

    def _reset_result_dialog_wait(self) -> None:
        self._result_wait_until = 0.0
        self._result_esc_due = 0.0
        self._result_esc_sent = 0
        self._result_hit_streak = 0
        self._result_miss_streak = 0
        self._result_last_check = 0.0
        self._result_last_kind = ""

    def _sample_result_esc_delay(self) -> float:
        """截断高斯拟人延迟（默认 1.15~1.85 s，均值 ~1.48 s），绝不使用固定死板时长。"""
        lo = max(0.3, float(self.settings_manager.get("remote_result_esc_delay_min_s", 1.15)))
        hi = max(lo + 0.1, float(self.settings_manager.get("remote_result_esc_delay_max_s", 1.85)))
        mu = lo + (hi - lo) * 0.48
        sigma = (hi - lo) * 0.28
        return max(lo, min(hi, self._result_rng.gauss(mu, sigma)))

    def _enter_result_dialog_wait(self, now: float) -> None:
        """测谎结束后进入结算弹窗观察窗：停住鼠标但暂保接管，发现管理员弹窗后拟人按 ESC。"""
        if self.remote_controller is not None:
            self.remote_controller.pause_tracking()
        self._reset_result_dialog_wait()
        self._result_wait_until = now + 6.5
        print("[remote] 测谎结束，进入结算弹窗观察窗（最多 6.5s，检出后拟人延迟按 ESC）", flush=True)

    def _tick_remote_result_dialog(self, frame, now: float) -> None:
        """非阻塞推进测谎结算弹窗识别与拟人按 ESC 关闭状态机。"""
        if self._result_wait_until <= 0.0:
            return
        if self.remote_client is None or not self._remote_session_active:
            self._reset_result_dialog_wait()
            return
        if now >= self._result_wait_until:
            reason = "result_dialog_closed" if self._result_esc_sent > 0 else "result_wait_timeout"
            self._stop_remote_session(reason)
            return
        # 每 ~80ms 检一次结算弹窗（耗时 <1.5ms）
        if (now - self._result_last_check) < 0.08:
            return
        self._result_last_check = now
        hit = self.result_dialog_detector.detect(frame)
        if hit.detected:
            self._result_hit_streak += 1
            self._result_miss_streak = 0
            self._result_last_kind = hit.kind
            if self._result_hit_streak >= 2 and self._result_esc_due <= 0.0:
                delay_s = self._sample_result_esc_delay()
                self._result_esc_due = now + delay_s
                # 若弹窗出现较晚，顺延观察窗确保能等到按完 ESC 并验证消失
                self._result_wait_until = max(self._result_wait_until, self._result_esc_due + 2.2)
                print(
                    f"[remote] 检测到测谎结算弹窗 kind={hit.kind} score={hit.score:.2f}，"
                    f"将在 {delay_s:.2f}s 后拟人按 ESC 关闭",
                    flush=True,
                )
            elif self._result_esc_due > 0.0 and now >= self._result_esc_due:
                hold_ms = self._result_rng.randint(58, 108)
                try:
                    self.remote_client.key_tap("esc", hold_ms=hold_ms)
                    self._result_esc_sent += 1
                    print(
                        f"[remote] 已发送硬件 ESC 关闭结算弹窗（第 {self._result_esc_sent} 次, hold={hold_ms}ms）",
                        flush=True,
                    )
                except Exception as exc:
                    print(f"[remote] 发送硬件 ESC 失败：{exc}", flush=True)
                    self._stop_remote_session("result_esc_error")
                    return
                if self._result_esc_sent >= 2:
                    # 最多补按 1 次，给 0.45s 让画面刷新后交还控制权
                    self._result_esc_due = now + 99.0
                    self._result_wait_until = min(self._result_wait_until, now + 0.45)
                else:
                    # 若未关掉，1.1~1.5s 后拟人补按一次
                    self._result_esc_due = now + self._result_rng.uniform(1.10, 1.50)
        else:
            self._result_hit_streak = 0
            self._result_miss_streak += 1
            if self._result_esc_sent > 0 and self._result_miss_streak >= 2:
                print(f"[remote] 结算弹窗已确认关闭（kind={self._result_last_kind}），释放接管", flush=True)
                self._stop_remote_session("result_dialog_closed")

    def _stop_remote_session(self, reason: str = "idle") -> None:
        """结束接管并归还控制权（幂等）。"""
        self._reset_result_dialog_wait()
        self._remote_session_active = False
        controller, client = self.remote_controller, self.remote_client
        self.remote_controller = None
        self.remote_client = None
        self._remote_last_click_pos = None
        if controller is not None:
            try:
                _st = controller.status()
                _cs = client.stats() if client is not None else {}
                print(
                    f"[remote] 接管结束 reason={reason} moves={_st.get('moves', 0)} "
                    f"clicks={_st.get('clicks', 0)} locate_ok={_st.get('locate_ok', 0)} "
                    f"(tpl={_st.get('locate_template', 0)},mot={_st.get('locate_motion', 0)}) "
                    f"locate_fail={_st.get('locate_fail', 0)} "
                    f"gain=({_st.get('gain_x')},{_st.get('gain_y')}) "
                    f"last_err={_st.get('last_err')} client_move_rel={_cs.get('move_rel', 0)}",
                    flush=True,
                )
            except Exception:
                pass
            try:
                controller.end(reason=reason)
            except Exception:
                pass
        if client is not None:
            try:
                client.close(reason=reason)
            except Exception:
                pass

    def _drive_remote_target(self, track_result, entering: bool) -> None:
        """把识别目标交给远程控制器：进入 ACTIVE 时 start，之后持续跟随。"""
        controller = self._ensure_remote_controller()
        if controller is None:
            return
        if entering or not self._remote_session_active or not controller.active:
            controller.start(game_type=self.target_title or "liedetect", phase="ACTIVE")
            self._remote_session_active = True
        x, y = float(track_result.x), float(track_result.y)
        # 测谎是悬停机制，默认不点击；如显式开启点击，则目标挪开 >60px 再点一次。
        want_click = bool(self.settings_manager.get("remote_click_enabled", False))
        if want_click and self._remote_last_click_pos is not None:
            lx, ly = self._remote_last_click_pos
            want_click = (x - lx) ** 2 + (y - ly) ** 2 > 60.0 ** 2
        controller.submit_target(
            x,
            y,
            click=want_click,
            confidence=float(getattr(track_result, "confidence", 1.0)),
            bounds=getattr(track_result, "dialog_roi", None),
        )
        if want_click:
            self._remote_last_click_pos = (x, y)

    def set_target(self, hwnd: int, title: str):
        with self.lock:
            if self.capturer:
                self.capturer.close()
                self.capturer = None
            self._stop_remote_session("target_changed")
            self.ring_recorder.clear()
            self.target_hwnd = hwnd
            self.target_title = title
            self.state_machine = self._make_state_machine()
            self._next_idle_preview_at = 0.0
            self._last_render_state = None
            self.processing_fps = self.preview_fps = 0.0
            self.is_capturing = False
            remote = bool(self.settings_manager.get("remote_override_enabled", False))
            if hwnd or remote:
                # 双机模式：共享内存取图；本地模式：原窗口抓屏（行为不变）。
                capturer = open_frame_source(self.settings_manager, hwnd=hwnd or 0, target_fps=self.target_fps)
                if capturer is not None:
                    self.capturer = capturer
                    self.is_capturing = True
                elif remote:
                    detail = get_last_open_error() or "双机模式无画面来源"
                    self.remote_error = f"共享内存 LocalKVM_Frame_v1 打不开：{detail}"
                    print(f"[remote] {self.remote_error}", flush=True)

    def _generate_blank_frame(self, text="正在等待小游戏窗口画面..."):
        if self._cached_blank_jpeg is not None and self._cached_blank_text == text:
            return self._cached_blank_jpeg
        frame = np.zeros((720, 1280, 3), dtype=np.uint8)
        frame[:] = (15, 23, 42)
        cv2.putText(frame, "LieDetector - Web Monitor", (40, 50),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (100, 200, 255), 2)
        cv2.putText(frame, text, (40, 240),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (180, 180, 180), 1)
        _, jpeg = cv2.imencode('.jpg', frame, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
        self._cached_blank_jpeg = jpeg.tobytes()
        self._cached_blank_text = text
        return self._cached_blank_jpeg

    def _process_loop(self):
        """核心算法与鼠标控制主循环；按新图像及实际处理耗时运行。"""
        ensure_default_desktop()
        last_frame_id = -1
        fps_frame_count = 0
        fps_timer = time.perf_counter()
        sm_res = None
        in_active_session = False
        session_start_perf = 0.0
        last_idle_check_time = 0.0
        last_remote_retry = 0.0
        processing_timer = time.perf_counter()
        processing_frames = 0
        
        while self.running:
            model_changed = self._apply_model_request()
            identity_changed = self._apply_identity_request()
            if model_changed or identity_changed:
                sm_res=None;last_frame_id=-1
                last_idle_check_time=0.
            with self.lock:
                cap = self.capturer
                cur_title = self.target_title
                streamers = self.streamer_count
            if self.model_selection.detector is None or self.identity_selection.model is None:
                # Keep HTTP/UI alive; no tracking or mouse updates without both weights.
                if streamers>0:
                    message = ('Identity motion weights unavailable - see Web UI'
                               if self.identity_selection.model is None else 'Select a local .pt model in the Web UI')
                    jpeg=self._generate_blank_frame(message)
                    with self.frame_condition:
                        self.latest_jpeg=jpeg;self.frame_seq+=1
                        self.frame_condition.notify_all()
                time.sleep(.05)
                continue
            
            if cap:
                # 采用精确 16ms 超时，与 60 FPS 帧率节奏无缝契合
                frame, is_minimized, frame_id = cap.wait_new_frame(last_frame_id, timeout=0.016)
                if is_minimized or frame is None:
                    if streamers > 0:
                        blank_min = draw_minimized_placeholder(cur_title)
                        with self.lock:
                            if self.pending_render_data is None:
                                self.pending_render_data = (blank_min, None, cur_title, self.fps, cap.capture_mode, None)
                                self.pending_render_event.set()
                    time.sleep(0.05)
                    continue
                elif frame_id == last_frame_id:
                    # 超时未到达新帧，直接循环重试，不额外 sleep
                    continue

                last_frame_id = frame_id
                now = time.perf_counter()

                # 内置环形缓存录像：推入纯净采集帧并检查非阻塞延迟收尾存盘
                self.ring_recorder.push_frame(frame, timestamp=now)
                self.ring_recorder.poll_flush(now=now)

                # 新捕获帧速率；算法调用速率和编码速率分别统计，避免混淆。
                fps_frame_count += 1
                time_diff = now - fps_timer
                if time_diff >= 0.5:
                    self.fps = fps_frame_count / time_diff
                    fps_frame_count = 0
                    fps_timer = now

                # 待机功耗优化：处于 IDLE 状态时，以 20 FPS (每 50ms) 探测小游戏弹窗/目标生成
                # 在没有小游戏的挂机跑图时间（99%的时间），避免无谓的全分辨率连通域计算与内存带宽占用
                is_idle = (self.state_name == "IDLE")
                if is_idle and (now - last_idle_check_time < 0.050):
                    if streamers > 0:
                        self._queue_preview(frame, sm_res, cur_title, self.fps, cap.capture_mode, now=now)
                    time.sleep(0.005)
                    continue

                last_idle_check_time = now
                # 阶段 A 埋点：本帧采集可用时刻（只读记录，不参与算法）。
                self.mouse_follower.telemetry.begin_frame(now)

                # ---------------- 人为随机误锁测试控制逻辑 ----------------
                fl_info = None
                with self.lock:
                    fl_active = self.false_lock_active
                    fl_trig = self.false_lock_trigger_time
                    fl_dur = self.false_lock_duration
                    fl_dist = getattr(self, 'false_lock_distance', 0.0)
                    fl_pos = self.false_lock_pos
                    fl_loc = self.false_lock_local
                    fl_rel = self.false_lock_release_time

                if fl_active:
                    elapsed = now - fl_trig
                    if elapsed >= fl_dur:
                        with self.lock:
                            self.false_lock_active = False
                            self.false_lock_release_time = now
                            fl_active = False
                            fl_rel = now
                        print(f"[*] [FalseLock] 人为误锁 (t={fl_dur:.1f}s, l={fl_dist:.0f}px) 到期，已解除强制锁定，底层真实算法引擎开始从误锁位置自愈复锁！")
                        fl_info = {
                            "active": False,
                            "remaining_sec": 0.0,
                            "duration_sec": fl_dur,
                            "distance_px": fl_dist,
                            "pos": fl_pos,
                            "phase": "RECOVERING"
                        }
                    else:
                        rem = max(0.0, fl_dur - elapsed)
                        if fl_pos and fl_loc:
                            fx, fy = fl_pos
                            flx, fly = fl_loc
                            # 在状态机每帧运算前，真实强力锚定底层算法引擎状态
                            tracker = self.state_machine.tracker
                            if hasattr(tracker, 'force_set_state'):
                                tracker.force_set_state(position=(flx, fly), smooth_output=(fx, fy))
                            else:
                                inner = getattr(tracker, 'engine', tracker)
                                inner.position = np.array([flx, fly], dtype=np.float32)
                                inner.velocity = np.zeros(2, dtype=np.float32)
                                inner.smooth_output = np.array([fx, fy], dtype=np.float32)
                                inner.smooth_velocity = np.zeros(2, dtype=np.float32)
                                inner.consecutive_low_conf = 0

                        fl_info = {
                            "active": True,
                            "remaining_sec": rem,
                            "duration_sec": fl_dur,
                            "distance_px": fl_dist,
                            "pos": fl_pos,
                            "phase": "LOCKING"
                        }
                elif (now - fl_rel) < 1.0 and fl_pos is not None:
                    fl_info = {
                        "active": False,
                        "remaining_sec": 0.0,
                        "duration_sec": fl_dur,
                        "distance_px": fl_dist,
                        "pos": fl_pos,
                        "phase": "RECOVERING"
                    }

                # 运行图形检测状态机 (传入当前高精度单调时钟时间戳)
                try:
                    sm_res = self.state_machine.update(frame, timestamp=now)
                    processing_frames += 1
                    elapsed = time.perf_counter() - processing_timer
                    if elapsed >= 0.5:
                        self.processing_fps = processing_frames / elapsed
                        processing_frames = 0
                        processing_timer = time.perf_counter()
                except Exception as e:
                    import traceback
                    print(f"[AlgorithmWorker] State machine exception: {e}")
                    traceback.print_exc()
                    self.state_machine.reset()
                    if in_active_session:
                        in_active_session = False
                        self.logger.end_session()
                        self.mouse_follower.on_game_ended()
                        self._stop_remote_session("exception")
                        self.ring_recorder.cancel_pending()
                    continue

                self.mouse_follower.telemetry.mark_infer_done()

                # Snapshot before the next algorithm frame can mutate tracker
                # candidates. The encoder only reads this frame-owned payload.
                if self.runtime['algorithm_version'].startswith('yolo-'):
                    sm_res.yolo_preview = (dict(candidate_snapshot(self.state_machine.tracker, frame.shape, now),
                                               startup_info=copy.deepcopy(getattr(self.state_machine.tracker, 'startup_info', {})),
                                               identity_info=copy.deepcopy(getattr(self.state_machine.tracker, 'identity_diagnostics', {})))
                                           if sm_res.state == DetectorState.ACTIVE else None)

                # 误锁激活期间保持输出和引擎锁定
                if fl_active and fl_pos and fl_loc:
                    fx, fy = fl_pos
                    flx, fly = fl_loc
                    tracker = self.state_machine.tracker
                    if hasattr(tracker, 'force_set_state'):
                        tracker.force_set_state(position=(flx, fly), smooth_output=(fx, fy))
                    if sm_res.track_result is not None:
                        sm_res.track_result.x = fx
                        sm_res.track_result.y = fy
                        sm_res.track_result.confidence = 0.99

                # 检查小游戏状态机事件并记录日志
                if sm_res.just_entered_active:
                    in_active_session = True
                    session_start_perf = now
                    init_roi = sm_res.track_result.dialog_roi if sm_res.track_result else None
                    self.logger.start_session(cur_title, init_roi, sm_res.target_shape)
                    self.mouse_follower.reset_for_new_game()

                # 双机模式：COUNTDOWN 阶段提前发 start 暂停 maple（防挂机走位/误按 ESC），回 IDLE 则自动释放
                _remote_on = bool(self.settings_manager.get("remote_override_enabled", False))
                if _remote_on:
                    if sm_res.state in (DetectorState.COUNTDOWN, DetectorState.ACTIVE) and self._result_wait_until > 0.0:
                        # 新测谎触发时立即中止上一局的结算弹窗等待
                        self._reset_result_dialog_wait()
                    if sm_res.state == DetectorState.COUNTDOWN and not self._remote_session_active:
                        _rc = self._ensure_remote_controller()
                        if _rc is not None:
                            try:
                                _rc.client.start(
                                    game_type=self.target_title or "liedetect",
                                    phase="COUNTDOWN",
                                )
                                self._remote_session_active = True
                            except Exception as _exc:
                                self.remote_error = f"COUNTDOWN 接管启动失败：{_exc}"
                    elif (
                        sm_res.state == DetectorState.IDLE
                        and self._remote_session_active
                        and not in_active_session
                        and self._result_wait_until <= 0.0
                    ):
                        self._stop_remote_session("countdown_cancelled")
                    elif sm_res.state == DetectorState.IDLE and self._result_wait_until > 0.0:
                        self._tick_remote_result_dialog(frame, now)

                # 小游戏进行中：实时更新物理鼠标跟随
                if (sm_res.state == DetectorState.ACTIVE and sm_res.track_result and sm_res.track_result.initialized
                        and (self.runtime['algorithm_version'] not in ('recovery-v3','recovery-v4') or sm_res.track_result.confidence >= 0.45)):
                    if _remote_on:
                        # 双机模式：目标走通用外部接管通道（24910，视觉闭环 + 相对位移），
                        # MouseFollower 那边已经在 update_position 里直接返回，不会碰 Win32。
                        self._drive_remote_target(sm_res.track_result, sm_res.just_entered_active)
                    else:
                        target_hwnd = getattr(cap, "effective_hwnd", cap.hwnd)
                        self.mouse_follower.update_position(
                            target_hwnd,
                            sm_res.track_result.x,
                            sm_res.track_result.y,
                            frame.shape[1],
                            frame.shape[0]
                        )

                if in_active_session:
                    offset_time = now - session_start_perf
                    motion_frame = self.mouse_follower.telemetry.close_frame()
                    # 双机模式：把 RemoteOverrideController 的真实视觉光标/预测光标/增益与漂移回写进 session 日志
                    if _remote_on and self.remote_controller is not None:
                        if motion_frame is None:
                            motion_frame = {}
                        _rst = self.remote_controller.status()
                        _obs = _rst.get("cursor")
                        _est = _rst.get("est_cursor")
                        _cur_pt = _obs if _obs is not None else _est
                        _tgt_pt = _rst.get("target")
                        if _tgt_pt is not None:
                            motion_frame["target_point"] = [round(float(_tgt_pt[0]), 2), round(float(_tgt_pt[1]), 2)]
                        if _cur_pt is not None:
                            motion_frame["cursor_point"] = [round(float(_cur_pt[0]), 2), round(float(_cur_pt[1]), 2)]
                        motion_frame["motion_backend"] = "remote-dual-loop-100hz"
                        motion_frame["cursor_backend"] = (
                            "remote-vision-smith" if _obs is not None else "remote-est-only"
                        )
                        motion_frame["cursor_age_ms"] = _rst.get("obs_age_ms")
                        motion_frame["last_cursor_write_offset_ms"] = _rst.get("last_move_age_ms")
                        motion_frame["motion_params"] = {
                            "gain_x": _rst.get("gain_x"),
                            "gain_y": _rst.get("gain_y"),
                            "est_latency_ms": _rst.get("est_latency_ms"),
                            "target_noise_px": _rst.get("target_noise_px"),
                            "drift_px": _rst.get("last_drift_px"),
                            "in_hold": _rst.get("in_hold"),
                            "in_hold_deadband": _rst.get("in_hold_deadband"),
                            "axis_hold_locked": _rst.get("axis_hold_locked"),
                            "vision_outlier_drops": _rst.get("vision_outlier_drops"),
                            "est_cursor": [round(float(_est[0]), 1), round(float(_est[1]), 1)] if _est is not None else None,
                            "human_pursuit": _rst.get("human_pursuit_enabled"),
                            "aim_drift_px": _rst.get("aim_drift_px"),
                            "in_reversal_lag": _rst.get("in_reversal_lag"),
                            "in_human_pause": _rst.get("in_human_pause"),
                            "pulse_gain": _rst.get("pulse_gain"),
                        }
                    # LIE_TRACK_PROFILE=1 时把逐阶段耗时带进会话日志，便于离线归因
                    stage_ms = getattr(self.state_machine.tracker, 'stage_ms', None)
                    if motion_frame is not None and stage_ms:
                        motion_frame['stage_ms'] = {k: round(float(v), 3) for k, v in stage_ms.items()}
                    tr = sm_res.track_result
                    cur_roi = tr.dialog_roi if tr else None
                    if fl_active:
                        fl_phase = "LOCKING"
                    elif (now - fl_rel) < 1.0 and fl_pos is not None:
                        fl_phase = "RECOVERING"
                    else:
                        fl_phase = "NONE"

                    self.logger.log_frame(
                        frame_idx=sm_res.session_frames,
                        timestamp=offset_time,
                        dialog_roi=cur_roi,
                        track_result=tr,
                        tracking_diagnostics=getattr(sm_res, 'yolo_preview', None),
                        is_false_lock=fl_active,
                        false_lock_phase=fl_phase,
                        motion=motion_frame
                    )

                if sm_res.just_exited_active and in_active_session:
                    in_active_session = False
                    self.logger.end_session()
                    self.mouse_follower.on_game_ended()
                    if (
                        _remote_on
                        and self._remote_session_active
                        and self.remote_client is not None
                        and bool(self.settings_manager.get("remote_result_esc_enabled", True))
                        and self.result_dialog_detector.ready
                    ):
                        self._enter_result_dialog_wait(now)
                    else:
                        self._stop_remote_session("game_end")

                    # 触发即时回放录像（内置环形缓存直录 MP4 或外部热键触发）
                    if self.settings_manager.get("replay_record_enabled", True):
                        replay_mode = str(
                            self.settings_manager.get("replay_record_mode", "builtin") or "builtin"
                        ).strip().lower()
                        if replay_mode == "hotkey":
                            replay_key = self.settings_manager.get("replay_hotkey", "Alt+F10")
                            def _delayed_replay(rk):
                                time.sleep(0.3)
                                simulate_hotkey(rk)
                            threading.Thread(target=_delayed_replay, args=(replay_key,), daemon=True).start()
                        else:
                            self.ring_recorder.schedule_save(
                                now=now,
                                target_shape=sm_res.target_shape,
                            )

                # 记录遥测数据
                self.state_name = sm_res.state.name
                self.target_shape = sm_res.target_shape
                self.session_frames = sm_res.session_frames
                self.capture_mode = cap.capture_mode

                if sm_res.state == DetectorState.COUNTDOWN:
                    if sm_res.dialog_bbox:
                        self.detected_box = list(sm_res.dialog_bbox)
                    else:
                        self.detected_box = None
                    if sm_res.dialog_center:
                        self.predicted_center = list(sm_res.dialog_center)
                    else:
                        self.predicted_center = None
                    self.diff_center = None
                elif sm_res.track_result and sm_res.track_result.dialog_roi:
                    self.detected_box = list(sm_res.track_result.dialog_roi)
                else:
                    self.detected_box = None

                if sm_res.state != DetectorState.COUNTDOWN:
                    if sm_res.track_result and sm_res.track_result.initialized:
                        self.predicted_center = [int(round(sm_res.track_result.x)), int(round(sm_res.track_result.y))]
                        if sm_res.track_result.diff_x > 0 and sm_res.track_result.diff_y > 0:
                            self.diff_center = [int(round(sm_res.track_result.diff_x)), int(round(sm_res.track_result.diff_y))]
                        else:
                            self.diff_center = None
                    else:
                        self.predicted_center = None
                        self.diff_center = None

                # 异步推流：只有当有客户端连接网页端推流时才提交渲染任务，0客户端时零开销
                if streamers > 0:
                    self._queue_preview(frame, sm_res, cur_title, self.fps, cap.capture_mode, fl_info, now=now)

            else:
                if in_active_session:
                    in_active_session = False
                    self.logger.end_session()
                    self.ring_recorder.cancel_pending()
                # 双机模式自动等待/附着 LocalKVM_Frame_v1 画面输出（支持先开订阅端、后开发布端，或发布端重启后自愈）
                if bool(self.settings_manager.get("remote_override_enabled", False)):
                    now_r = time.perf_counter()
                    if now_r - last_remote_retry >= 1.0:
                        last_remote_retry = now_r
                        try:
                            new_cap = open_frame_source(self.settings_manager, hwnd=0, target_fps=self.target_fps)
                        except Exception as _exc:
                            new_cap = None
                            self.remote_error = f"共享内存附着异常：{_exc}"
                        if new_cap is not None:
                            with self.lock:
                                if self.capturer is None:
                                    self.capturer = new_cap
                                    self.is_capturing = True
                                    self.capture_mode = new_cap.capture_mode
                                    self.target_title = "LocalKVM-SHM"
                                    self.remote_error = None
                                    print(f"[remote] 已自动接入共享内存 {new_cap.capture_mode}", flush=True)
                                else:
                                    new_cap.close()
                        else:
                            detail = get_last_open_error()
                            if detail:
                                self.remote_error = detail
                with self.lock:
                    streamers = self.streamer_count
                if streamers > 0:
                    blank_bytes = self._generate_blank_frame()
                    with self.frame_condition:
                        self.latest_jpeg = blank_bytes
                        self.frame_seq += 1
                        self.frame_condition.notify_all()
                time.sleep(0.1)

    def trigger_false_lock(self, duration: float = 1.0, distance: float = 200.0) -> dict:
        """人为强行向小游戏区域内注入误锁扰动：从按下瞬间的检测位置出发，向随机方向偏移距离 l (像素)，持续锁定 t 秒。"""
        with self.lock:
            now = time.perf_counter()
            roi = None
            if self.state_machine.state == DetectorState.ACTIVE and self.state_machine.last_dialog_roi:
                roi = self.state_machine.last_dialog_roi
            elif self.state_machine.state == DetectorState.COUNTDOWN and self.state_machine.last_dialog_bbox:
                roi = self.state_machine.last_dialog_bbox
            elif self.detected_box:
                roi = self.detected_box

            if roi is None or len(roi) != 4 or roi[2] < 100 or roi[3] < 100:
                return {
                    "status": "warning",
                    "message": "当前未检测到小游戏区域，请在小游戏开始后（ACTIVE/COUNTDOWN 状态）点击注入误锁"
                }

            duration = max(0.1, min(10.0, float(duration)))
            target_distance = max(10.0, float(distance))

            bx, by, bw, bh = [int(v) for v in roi]
            if self.predicted_center:
                cur_x, cur_y = float(self.predicted_center[0]), float(self.predicted_center[1])
            elif hasattr(self.state_machine.tracker, 'smooth_output') and self.state_machine.tracker.smooth_output is not None:
                cur_x, cur_y = float(self.state_machine.tracker.smooth_output[0]), float(self.state_machine.tracker.smooth_output[1])
            else:
                cur_x, cur_y = float(bx + bw / 2.0), float(by + bh / 2.0)

            pad_x = max(12, int(bw * 0.08))
            pad_y = max(12, int(bh * 0.08))
            min_x = bx + pad_x
            max_x = bx + bw - pad_x
            min_y = by + pad_y
            max_y = by + bh - pad_y

            import math
            import random

            num_angles = 360
            valid_candidates = []
            for i in range(num_angles):
                theta = 2.0 * math.pi * (i / float(num_angles))
                cand_x = cur_x + target_distance * math.cos(theta)
                cand_y = cur_y + target_distance * math.sin(theta)
                if min_x <= cand_x <= max_x and min_y <= cand_y <= max_y:
                    valid_candidates.append((theta, cand_x, cand_y))

            if valid_candidates:
                chosen_theta, best_fx, best_fy = random.choice(valid_candidates)
            else:
                rand_theta = random.uniform(0, 2.0 * math.pi)
                raw_x = cur_x + target_distance * math.cos(rand_theta)
                raw_y = cur_y + target_distance * math.sin(rand_theta)
                best_fx = max(float(min_x), min(float(max_x), raw_x))
                best_fy = max(float(min_y), min(float(max_y), raw_y))
                chosen_theta = math.atan2(best_fy - cur_y, best_fx - cur_x)

            deg = (math.degrees(chosen_theta) + 360.0) % 360.0
            flx = best_fx - bx
            fly = best_fy - by
            dist_from_cur = float(math.hypot(best_fx - cur_x, best_fy - cur_y))

            self.false_lock_active = True
            self.false_lock_trigger_time = now
            self.false_lock_duration = float(duration)
            self.false_lock_distance = float(dist_from_cur)
            self.false_lock_target_distance = float(target_distance)
            self.false_lock_direction_deg = float(deg)
            self.false_lock_pos = (float(best_fx), float(best_fy))
            self.false_lock_local = (float(flx), float(fly))

            # 立即覆盖当前追踪器内部真实算法引擎状态
            tracker = self.state_machine.tracker
            if hasattr(tracker, 'force_set_state'):
                tracker.force_set_state(position=(flx, fly), smooth_output=(best_fx, best_fy))
            else:
                inner = getattr(tracker, 'engine', tracker)
                inner.position = np.array([flx, fly], dtype=np.float32)
                inner.velocity = np.zeros(2, dtype=np.float32)
                inner.smooth_output = np.array([best_fx, best_fy], dtype=np.float32)
                inner.smooth_velocity = np.zeros(2, dtype=np.float32)
                inner.consecutive_low_conf = 0

            print(f"[*] [FalseLock] 成功注入人为误锁: 屏幕坐标=({best_fx:.1f}, {best_fy:.1f}), 偏离原目标={dist_from_cur:.1f}px (设定l={target_distance:.0f}px), 角度={deg:.1f}°, 持续t={duration:.1f}s")

            # 记录误锁事件到日志汇总中
            event_data = {
                "event_id": len(self.logger.current_session.get("false_lock_events", [])) + 1 if self.logger.current_session else 1,
                "duration_sec": float(duration),
                "target_distance_param_l": float(target_distance),
                "distance_from_target_px": round(dist_from_cur, 1),
                "direction_angle_deg": round(deg, 1),
                "false_pos_global": [round(best_fx, 1), round(best_fy, 1)],
                "false_pos_local": [round(flx, 1), round(fly, 1)],
                "target_pos_before_lock": [round(cur_x, 1), round(cur_y, 1)],
                "trigger_frame_idx": self.session_frames
            }
            self.logger.record_false_lock(event_data)

            return {
                "status": "ok",
                "message": f"已成功注入误锁(t={duration:.1f}s, l={dist_from_cur:.0f}px)！位置: ({best_fx:.0f}, {best_fy:.0f})，方向: {deg:.0f}°",
                "pos": [round(best_fx, 1), round(best_fy, 1)],
                "duration": float(duration),
                "distance": round(dist_from_cur, 1),
                "target_distance": round(target_distance, 1),
                "angle_deg": round(deg, 1)
            }

    def get_remote_status(self) -> dict:
        """双机模式状态（只读快照，供 /api/status 与 UI 用）。"""
        enabled = bool(self.settings_manager.get("remote_override_enabled", False))
        capturer = self.capturer
        source_stats = capturer.stats() if hasattr(capturer, "stats") else None
        controller = self.remote_controller
        return {
            "enabled": enabled,
            "host": str(self.settings_manager.get("remote_override_host", "127.0.0.1")),
            "port": int(self.settings_manager.get("remote_override_port", 24910)),
            "frame_source": source_stats,
            "session_active": self._remote_session_active,
            "controller": controller.status() if controller is not None else None,
            "client": self.remote_client.stats() if self.remote_client is not None else None,
            "error": self.remote_error,
        }

    def get_status(self):
        with self.lock:
            now = time.perf_counter()
            fl_active = self.false_lock_active
            rem_sec = max(0.0, round(self.false_lock_duration - (now - self.false_lock_trigger_time), 2)) if fl_active else 0.0
            return {
                "version": APP_VERSION,
                "algorithm_version": self.runtime["algorithm_version"],
                "runtime": self.runtime,
                "model": self.model_selection.snapshot(),
                "identity_model": self.identity_selection.snapshot(),
                "recognition_ready": self.model_selection.detector is not None and self.identity_selection.model is not None,
                "initial_target_coverage": copy.deepcopy(getattr(self.state_machine.tracker,'startup_info',{}).get('initial_target_coverage')),
                "build_time": BUILD_TIME,
                "target_title": self.target_title,
                "target_hwnd": self.target_hwnd,
                "is_capturing": self.is_capturing,
                "capture_mode": self.capture_mode,
                "remote": self.get_remote_status(),
                "fps": round(self.fps, 1),
                "performance": {
                    "opencv_threads": cv2.getNumThreads(),
                    "capture_target_fps": self.target_fps,
                    "idle_detection_interval_ms": 50,
                    "idle_preview_target_fps": 15,
                    "processing_fps": round(self.processing_fps, 1),
                    "preview_fps": round(self.preview_fps, 1) if self.streamer_count else 0.0,
                },
                "state": self.state_name,
                "target_shape": self.target_shape,
                "detected_box": self.detected_box,
                "predicted_center": self.predicted_center,
                "diff_center": self.diff_center,
                "session_frames": self.session_frames,
                "is_logging": self.logger.current_session is not None,
                "mouse_active": self.mouse_follower.is_active,
                "mouse_interrupted": self.mouse_follower.interrupted,
                "mouse_target_screen": self.mouse_follower.last_target_screen,
                "mouse_motion": self.mouse_follower.get_motion_status(),
                "motion_latency": self.mouse_follower.get_latency_status(),
                "recorder": {
                    "mode": str(self.settings_manager.get("replay_record_mode", "builtin") or "builtin"),
                    **self.ring_recorder.status(),
                },
                "false_lock": {
                    "active": fl_active,
                    "remaining_sec": rem_sec,
                    "duration_sec": self.false_lock_duration if fl_active else 0.0,
                    "distance_px": getattr(self, 'false_lock_distance', 0.0) if fl_active else 0.0,
                    "pos": self.false_lock_pos if fl_active else None
                }
            }

    def get_settings(self):
        s = self.settings_manager.load()
        s["mouse_interrupted"] = self.mouse_follower.interrupted
        s["mouse_motion"] = self.mouse_follower.get_motion_status()
        return s

    def update_settings(self, new_settings: dict):
        before = bool(self.settings_manager.get("remote_override_enabled", False))
        saved = self.settings_manager.save(new_settings)
        self._sync_ring_recorder_settings()
        after = bool(self.settings_manager.get("remote_override_enabled", False))
        if before != after:
            self._apply_remote_toggle(after)
        return saved

    def _apply_remote_toggle(self, enabled: bool):
        """双机模式开关变化后重建帧源。

        IDLE 时立即重建（画面来源跟着变，用户不必再点一次「锁定监视」）；
        追踪中只给提示，等停止后再切，避免在主循环读帧时把 capturer 换掉。
        """
        if self.state_name != "IDLE":
            self.remote_error = "双机模式已切换，但当前正在追踪 —— 停止后再开始才会更换画面来源"
            return
        self.remote_error = None
        if self.target_hwnd or enabled:
            self.set_target(self.target_hwnd, self.target_title)

global_engine = None  # Importing preview/tests must not start YOLO/input workers.

HTML_PAGE = """<!DOCTYPE html>
<html lang="zh-CN">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>图形识别与追踪 - Web 控制中心</title>
    <style>
        :root {
            --bg-primary: #0f172a;
            --bg-secondary: #1e293b;
            --bg-card: #1e293b;
            --text-primary: #f8fafc;
            --text-secondary: #94a3b8;
            --accent: #38bdf8;
            --accent-hover: #0ea5e9;
            --green: #22c55e;
            --yellow: #eab308;
            --red: #ef4444;
            --border: #334155;
        }
        * { box-sizing: border-box; margin: 0; padding: 0; font-family: 'Segoe UI', system-ui, -apple-system, sans-serif; }
        body { background-color: var(--bg-primary); color: var(--text-primary); min-height: 100vh; padding: 20px; }
        .header { display: flex; align-items: center; justify-content: space-between; padding-bottom: 20px; border-bottom: 1px solid var(--border); margin-bottom: 24px; }
        .header h1 { font-size: 1.5rem; font-weight: 600; display: flex; align-items: center; gap: 10px; }
        .badge { font-size: 0.75rem; padding: 4px 10px; border-radius: 9999px; font-weight: 500; }
        .badge-online { background: rgba(34, 197, 94, 0.2); color: var(--green); border: 1px solid var(--green); }
        .badge-warning { background: rgba(249, 115, 22, 0.25); color: #fb923c; border: 1px solid #f97316; }
        .badge-tracking { background: rgba(234, 179, 8, 0.2); color: var(--yellow); border: 1px solid var(--yellow); }
        .badge-idle { background: rgba(148, 163, 184, 0.2); color: var(--text-secondary); border: 1px solid var(--border); }
        
        .main-grid { display: grid; grid-template-columns: 1fr 380px; gap: 24px; }
        @media (max-width: 1024px) { .main-grid { grid-template-columns: 1fr; } }
        
        .stream-card { background: var(--bg-secondary); border-radius: 12px; border: 1px solid var(--border); overflow: hidden; display: flex; flex-direction: column; }
        .stream-card-header { padding: 12px 20px; background: rgba(0,0,0,0.2); font-weight: 500; font-size: 0.95rem; border-bottom: 1px solid var(--border); display: flex; justify-content: space-between; }
        .stream-container { position: relative; width: 100%; min-height: 480px; background: #000; display: flex; align-items: center; justify-content: center; overflow: hidden; }
        .stream-container img { width: 100%; height: auto; max-height: 75vh; object-fit: contain; }

        .control-panel { display: flex; flex-direction: column; gap: 20px; }
        .card { background: var(--bg-secondary); border-radius: 12px; border: 1px solid var(--border); padding: 18px; }
        .card h2 { font-size: 1.1rem; margin-bottom: 14px; font-weight: 600; color: var(--accent); display: flex; justify-content: space-between; align-items: center; }
        
        .form-group { margin-bottom: 14px; }
        .form-group label { display: block; font-size: 0.85rem; color: var(--text-secondary); margin-bottom: 6px; }
        select, input[type="text"], input[type="number"] { width: 100%; background: #0f172a; border: 1px solid var(--border); color: #fff; padding: 9px 11px; border-radius: 6px; font-size: 0.9rem; outline: none; }
        select:focus, input[type="text"]:focus, input[type="number"]:focus { border-color: var(--accent); }
        .btn-group { display: flex; gap: 10px; margin-top: 10px; }
        button { flex: 1; padding: 9px 12px; border-radius: 6px; border: none; font-weight: 600; cursor: pointer; transition: 0.2s; font-size: 0.85rem; }
        .btn-primary { background: var(--accent); color: #0f172a; }
        .btn-primary:hover { background: var(--accent-hover); }
        .btn-secondary { background: var(--border); color: var(--text-primary); }
        .btn-secondary:hover { background: #475569; }
        .btn-success { background: #16a34a; color: #fff; }
        .btn-success:hover { background: #15803d; }
        .btn-danger { background: #ef4444; color: #fff; }
        .btn-danger:hover { background: #dc2626; }
        .btn-warning { background: #f59e0b; color: #0f172a; }
        .btn-warning:hover { background: #d97706; }

        /* 开关切换行样式 */
        .switch-row { display: flex; justify-content: space-between; align-items: center; padding: 9px 0; border-bottom: 1px solid rgba(255,255,255,0.06); }
        .switch-row:last-child { border-bottom: none; }
        .switch-label { font-size: 0.88rem; color: #f8fafc; display: flex; flex-direction: column; gap: 2px; }
        .switch-desc { font-size: 0.75rem; color: var(--text-secondary); }
        .toggle-switch { position: relative; display: inline-block; width: 44px; height: 24px; flex-shrink: 0; }
        .toggle-switch input { opacity: 0; width: 0; height: 0; }
        .slider { position: absolute; cursor: pointer; top: 0; left: 0; right: 0; bottom: 0; background-color: var(--border); transition: .25s; border-radius: 24px; }
        .slider:before { position: absolute; content: ""; height: 18px; width: 18px; left: 3px; bottom: 3px; background-color: white; transition: .25s; border-radius: 50%; }
        input:checked + .slider { background-color: var(--green); }
        input:checked + .slider:before { transform: translateX(20px); }
        input:disabled + .slider { cursor: not-allowed; }

        .metric-list { display: flex; flex-direction: column; gap: 8px; }
        .metric-row { display: flex; justify-content: space-between; font-size: 0.88rem; padding: 7px 12px; background: rgba(0,0,0,0.25); border-radius: 6px; }
        .metric-label { color: var(--text-secondary); }
        .metric-value { font-weight: 600; font-family: 'Consolas', monospace; color: #fff; }

        /* 日志会话列表 */
        .session-list { max-height: 200px; overflow-y: auto; display: flex; flex-direction: column; gap: 8px; padding-right: 4px; }
        .session-list::-webkit-scrollbar { width: 6px; }
        .session-list::-webkit-scrollbar-thumb { background: var(--border); border-radius: 3px; }
        .session-item { background: rgba(0,0,0,0.3); border: 1px solid var(--border); border-radius: 8px; padding: 10px; font-size: 0.82rem; }
        .session-item-header { display: flex; justify-content: space-between; align-items: center; margin-bottom: 6px; }
        .session-item-body { color: var(--text-secondary); line-height: 1.4; margin-bottom: 8px; }
        .session-actions { display: flex; gap: 6px; }
        .session-actions a, .session-actions button { padding: 4px 8px; font-size: 0.75rem; text-decoration: none; border-radius: 4px; text-align: center; font-weight: 600; }
        .tag-recording { background: rgba(234, 179, 8, 0.2); color: var(--yellow); border: 1px solid var(--yellow); padding: 2px 6px; border-radius: 4px; font-size: 0.7rem; }
        .tag-done { background: rgba(34, 197, 94, 0.2); color: var(--green); border: 1px solid var(--green); padding: 2px 6px; border-radius: 4px; font-size: 0.7rem; }
        
        .status-pill { font-size: 0.75rem; padding: 2px 8px; border-radius: 4px; font-weight: 600; }
        .pill-off { background: rgba(148, 163, 184, 0.2); color: var(--text-secondary); }
        .pill-active { background: rgba(34, 197, 94, 0.2); color: var(--green); border: 1px solid var(--green); }
        .pill-interrupted { background: rgba(239, 68, 68, 0.2); color: var(--red); border: 1px solid var(--red); }
        .load-warning { margin: 16px 24px; padding: 16px; border: 2px solid #f87171; border-radius: 10px; background: #450a0a; color: #fecaca; font-weight: 700; overflow-wrap: anywhere; }
        .selection-panel { border: 2px solid #f87171; background: #450a0a; }
        .selection-panel.is-ready { border-color: #4ade80; background: #052e16; }
        .selection-panel summary { cursor: pointer; color: #fecaca; font-weight: 700; line-height: 1.6; overflow-wrap: anywhere; }
        .selection-panel.is-ready summary { color: #86efac; }
        .selection-panel .selection-body { margin-top: 14px; }
    </style>
</head>
<body>
    <div class="header">
        <h1>
            <span>图形识别与追踪系统</span>
            <span style="font-size: 0.85rem; font-weight: normal; color: var(--text-secondary);">Web 实时监视与控制中心</span>
            <span id="app-version-badge" class="badge" style="background: rgba(56, 189, 248, 0.2); color: var(--accent); border: 1px solid var(--accent); font-size: 0.75rem; font-family: monospace;">v2.3.0-2K-Accel</span>
        </h1>
        <div style="display: flex; align-items: center; gap: 10px;">
            <span id="build-time-tag" style="font-size: 0.75rem; color: var(--text-secondary); font-family: monospace;">Build: 2026.09.13-v2.3</span>
            <div id="global-status-badge" class="badge badge-idle">STATUS: IDLE</div>
        </div>
    </div>

    <div id="load-warning" class="load-warning" role="status" aria-live="polite">
        正在检查 YOLO 模型和身份评分权重的加载状态…
    </div>
    <div class="main-grid">
        <!-- 视频实时流监控 -->
        <div class="stream-card">
            <div class="stream-card-header">
                <span>实时画面（待机预览最多 15 FPS，游戏时按处理速度更新）</span>
                <span id="stream-info-tag" style="font-size: 0.8rem; color: var(--text-secondary);">无活跃窗口</span>
            </div>
            <div class="stream-container">
                <img id="mjpeg-stream" src="/stream.mjpg" alt="Video Stream">
            </div>
            <div style="padding:10px 16px;color:#cbd5e1;font-size:13px;line-height:1.6">
                <span style="color:#00ffff">青色框：全部YOLO候选</span> ·
                <span style="color:#ff40ff;font-weight:700">粗洋红框 TARGET：算法当前选中的真目标候选</span> ·
                红色准星：平滑输出位置。没有选中候选时仅显示预测准星；框编号是本帧序号。
            </div>
        </div>

        <!-- 状态与控制侧边栏 -->
        <div class="control-panel">
            <details id="model-selection-panel" class="card selection-panel" open>
                <summary id="model-selection-summary">YOLO 模型选择 · 未加载</summary>
                <div class="selection-body">
                <div id="model-message" role="status" aria-live="polite" style="overflow-wrap: anywhere;">正在检查 YOLO 模型…</div>
                <p style="font-size: .85rem; color: var(--text-secondary); line-height: 1.5;">选择运行服务器这台电脑上的 .pt 文件。小游戏进行中或准备中不能更换；取消或加载失败时保留原模型。本次选择在服务重启后恢复默认。</p>
                <button id="btn-model-pick" class="btn-primary" onclick="selectLocalModel()">选择本地 .pt 文件</button>
                <div class="form-group" style="margin-top: 12px;">
                    <label for="model-path">也可填写本机模型完整路径：</label>
                    <input id="model-path" type="text" placeholder="粘贴本机 .pt 文件完整路径" style="width: 100%; box-sizing: border-box;" aria-label="PT模型完整路径">
                </div>
                <button id="btn-model-load" class="btn-secondary" onclick="selectLocalModel(true)">加载路径中的模型</button>
                </div>
            </details>
            <p id="model-coverage" style="font-size: .85rem; color: #fbbf24; line-height: 1.5; margin: 0;"></p>
            <details id="identity-selection-panel" class="card selection-panel" open>
                <summary id="identity-selection-summary">身份权重选择 · 未加载</summary>
                <div class="selection-body">
                <div id="identity-message" role="status" aria-live="polite" style="overflow-wrap: anywhere;">正在检查身份评分权重…</div>
                <p style="font-size: .85rem; color: var(--text-secondary); line-height: 1.5;">选择运行服务器这台电脑上的身份评分 .json 文件。小游戏进行中或准备中不能更换；取消或加载失败时保留原权重。本次选择在服务重启后恢复默认。</p>
                <button id="btn-identity-pick" class="btn-primary" onclick="selectIdentityModel()">选择本地 .json 文件</button>
                <div class="form-group" style="margin-top: 12px;">
                    <label for="identity-path">也可填写本机 JSON 文件完整路径：</label>
                    <input id="identity-path" type="text" placeholder="粘贴本机 .json 文件完整路径" style="width: 100%; box-sizing: border-box;" aria-label="身份权重完整路径">
                </div>
                <button id="btn-identity-load" class="btn-secondary" onclick="selectIdentityModel(true)">加载路径中的权重</button>
                <div id="identity-selection-result" role="status" aria-live="polite" style="margin-top: 8px; overflow-wrap: anywhere;"></div>
                </div>
            </details>
            <!-- 窗口绑定 -->
            <div class="card">
                <h2>目标窗口选择</h2>
                <div class="form-group">
                    <label for="window-select">选择捕获的应用程序窗口：</label>
                    <select id="window-select"></select>
                </div>
                <div class="btn-group">
                    <button class="btn-secondary" onclick="fetchWindows()">刷新列表</button>
                    <button class="btn-primary" onclick="bindWindow()">锁定监视</button>
                </div>
                <div style="margin-top: 14px; padding-top: 12px; border-top: 1px solid var(--border); font-size: 0.8rem; color: var(--text-secondary);">
                    或改用双机模式（画面不取自本机窗口，鼠标走接管通道）
                </div>
                <div class="switch-row" style="margin-top: 4px;">
                    <div class="switch-label">
                        <label for="chk-remote-override">双机模式（共享内存取图 + 接管通道）</label>
                        <span class="switch-desc">画面从通用共享内存画面输出（<b>LocalKVM_Frame_v1</b>，供外部本地进程只读订阅）读取 1366×768 还原帧；相对控鼠与按键经通用外部接管通道（回环 TCP NDJSON，默认 127.0.0.1:24910，支持外部进程请求暂停挂机并转发相对控鼠/按键指令至硬件 HID）发送。<b>开启后本机不抓游戏窗口、不调用任何 Win32 鼠标合成 API</b>；外部接管通道需先就绪。默认关闭</span>
                    </div>
                    <label class="toggle-switch">
                        <input type="checkbox" id="chk-remote-override" onchange="updateRemoteControls(); saveSettings()">
                        <span class="slider"></span>
                    </label>
                </div>
                <div id="row-remote-host" class="form-group" style="margin: 8px 0 10px 0;">
                    <label for="inp-remote-host">接管通道地址</label>
                    <div style="display:flex; gap:8px;">
                        <input type="text" id="inp-remote-host" value="127.0.0.1" style="flex:2;" onchange="saveSettings()">
                        <input type="number" id="inp-remote-port" value="24910" min="1" max="65535" style="flex:1;" onchange="saveSettings()">
                    </div>
                    <span class="switch-desc">maple 的 <code>override_server.py</code> 监听地址与端口。看门狗 TTL 2 s，心跳 500 ms；对端超时未收到心跳会自动归还控制权</span>
                </div>
                <div id="row-remote-template" class="form-group" style="margin: 8px 0 10px 0;">
                    <label for="inp-remote-template">游戏指针模板（单文件 / 多路径 / 文件夹）</label>
                    <input type="text" id="inp-remote-template" placeholder="支持填文件夹路径，或用 ; 分隔多个指针 PNG 路径" style="width:100%;" onchange="saveSettings()">
                    <span class="switch-desc">支持单个 PNG、用 <code>;</code> / <code>,</code> / 换行分隔多个指针路径，或填文件夹路径自动扫描 <code>.png/.jpg/.bmp</code>（适配系统指针、游戏手指、测谎绿色光标切换）。留空时退回「微动帧差」定位</span>
                </div>
                <div id="row-remote-params" class="form-group" style="margin: 8px 0 10px 0;">
                    <label for="inp-remote-damping">闭环阻尼：<span id="remote-damping-value">0.72</span>
                        <span class="switch-desc">每步只走「剩余误差 × 阻尼」，天然先快后慢；单步封顶 80 px，误差 ≤3 px 判定到位</span></label>
                    <input type="range" id="inp-remote-damping" min="0.4" max="0.9" step="0.02" value="0.72"
                           style="width: 100%;" oninput="updateRemoteControls()" onchange="saveSettings()">
                </div>
            </div>

            <!-- 识别框显示设置 -->
            <div class="card">
                <h2>画面显示</h2>
                <div class="switch-row">
                    <div class="switch-label">
                        <label for="chk-show-boxes">显示识别框</label>
                        <span class="switch-desc">仅控制预览显示，不影响识别与鼠标跟随</span>
                    </div>
                    <label class="toggle-switch">
                        <input type="checkbox" id="chk-show-boxes" checked onchange="updateBoxControls(); saveSettings()" aria-label="显示识别框">
                        <span class="slider"></span>
                    </label>
                </div>
                <div id="row-show-decoys" class="switch-row" style="margin-left: 18px; padding-left: 12px; border-left: 2px solid var(--border);">
                    <div class="switch-label">
                        <label for="chk-show-decoys">显示假目标</label>
                        <span class="switch-desc">显示未选中的候选框（青色）</span>
                    </div>
                    <label class="toggle-switch">
                        <input type="checkbox" id="chk-show-decoys" checked onchange="saveSettings()" aria-label="显示假目标">
                        <span class="slider"></span>
                    </label>
                </div>
            </div>

            <!-- 鲁棒性与误锁测试 -->
            <details id="robustness-panel" class="card" style="border: 1px solid rgba(245, 158, 11, 0.45); background: linear-gradient(180deg, rgba(30, 41, 59, 0.95) 0%, rgba(15, 23, 42, 0.95) 100%);">
                <summary style="color: #fbbf24; cursor: pointer; font-weight: 700; padding: 4px 0;">
                    <span>⚡ 鲁棒性扰动测试 (自定义误锁)</span>
                    <span id="badge-false-lock" class="badge badge-idle" style="font-size: 0.72rem; padding: 2px 8px;">待机 (等待小游戏)</span>
                </summary>
                <div style="font-size: 0.82rem; color: var(--text-secondary); margin: 12px 0; line-height: 1.45;">
                    在小游戏进行中点击按键，强行将目标追踪中心<b style="color: #fbbf24;">以当前目标为基准，向随机方向偏移距离 l，并强制锁定持续 t 秒</b>。画面以醒目方框与倒计时标出，检验算法的自愈复锁与抗脱轨平滑回正性能。
                </div>
                
                <!-- 参数配置：误锁时间 t 与 偏离距离 l -->
                <div style="display: grid; grid-template-columns: 1fr 1fr; gap: 10px; margin-bottom: 10px;">
                    <div>
                        <label for="inp-fl-duration" style="display: block; font-size: 0.8rem; color: #cbd5e1; margin-bottom: 4px;">
                            误锁时间 <b style="color: #fbbf24;">t</b> (秒):
                        </label>
                        <input type="number" id="inp-fl-duration" value="1.0" min="0.1" max="10.0" step="0.1"
                               style="width: 100%; box-sizing: border-box; padding: 7px 10px; background: rgba(15, 23, 42, 0.85); border: 1px solid #475569; border-radius: 6px; color: #f8fafc; font-size: 0.88rem;"
                               oninput="updateFalseLockButtonText()">
                    </div>
                    <div>
                        <label for="inp-fl-distance" style="display: block; font-size: 0.8rem; color: #cbd5e1; margin-bottom: 4px;">
                            偏离距离 <b style="color: #fbbf24;">l</b> (像素):
                        </label>
                        <input type="number" id="inp-fl-distance" value="200" min="30" max="600" step="10"
                               style="width: 100%; box-sizing: border-box; padding: 7px 10px; background: rgba(15, 23, 42, 0.85); border: 1px solid #475569; border-radius: 6px; color: #f8fafc; font-size: 0.88rem;"
                               oninput="updateFalseLockButtonText()">
                    </div>
                </div>

                <!-- 快速预设按钮组 -->
                <div style="display: flex; gap: 6px; margin-bottom: 12px;">
                    <button type="button" class="btn-secondary" style="flex: 1; padding: 5px 6px; font-size: 0.76rem; border-radius: 4px;" onclick="applyFalseLockPreset(0.5, 120)">轻微 (0.5s/120px)</button>
                    <button type="button" class="btn-secondary" style="flex: 1; padding: 5px 6px; font-size: 0.76rem; border-radius: 4px;" onclick="applyFalseLockPreset(1.0, 200)">标准 (1.0s/200px)</button>
                    <button type="button" class="btn-secondary" style="flex: 1; padding: 5px 6px; font-size: 0.76rem; border-radius: 4px;" onclick="applyFalseLockPreset(2.0, 320)">深度 (2.0s/320px)</button>
                </div>

                <button id="btn-false-lock" class="btn-warning" style="width: 100%; padding: 11px 16px; border-radius: 8px; border: none; font-weight: bold; cursor: pointer; transition: 0.2s; font-size: 0.92rem; display: flex; align-items: center; justify-content: center; gap: 8px;" onclick="injectFalseLock()">
                    <span id="btn-false-lock-text">⚡ 注入人为随机误锁 (t=1.0s, l=200px)</span>
                </button>
                <div id="false-lock-msg" style="margin-top: 8px; font-size: 0.8rem; color: #fbbf24; text-align: center; min-height: 18px;"></div>
            </details>

            <!-- 自动化与控制设置 -->
            <div class="card">
                <h2>自动化与热键配置</h2>
                
                <!-- 鼠标控制 -->
                <div class="switch-row">
                    <div class="switch-label">
                        <span>允许鼠标自动跟随识别中心</span>
                        <span class="switch-desc">小游戏进行中跟随目标，结束后释放</span>
                    </div>
                    <label class="toggle-switch">
                        <input type="checkbox" id="chk-mouse-control" onchange="saveSettings()">
                        <span class="slider"></span>
                    </label>
                </div>
                <div class="switch-row" style="margin-left: 18px; padding-left: 12px; border-left: 2px solid var(--border);">
                    <div class="switch-label">
                        <label for="chk-mouse-humanized">启用拟人轨迹</label>
                        <span class="switch-desc">平滑加减速、轻微弧线与终点收敛；关闭后恢复即时跟随</span>
                    </div>
                    <label class="toggle-switch">
                        <input type="checkbox" id="chk-mouse-humanized" checked onchange="updateMouseMotionControls(); saveSettings()">
                        <span class="slider"></span>
                    </label>
                </div>
                <div id="row-mouse-motion-backend" class="form-group" style="margin: 8px 0 10px 30px;">
                    <label for="sel-mouse-motion-backend">轨迹模式：</label>
                    <select id="sel-mouse-motion-backend" style="width: 100%;" onchange="updateMouseMotionControls(); saveSettings()">
                        <option value="bezier">HumanCursor 贝塞尔</option>
                    </select>
                    <div id="mouse-backend-status" class="switch-desc" style="margin-top: 6px;">等待轨迹运行状态</div>
                </div>
                <div id="row-mouse-motion-speed" class="form-group" style="margin: 8px 0 10px 30px;">
                    <label for="inp-mouse-motion-speed">轨迹速度：<span id="mouse-motion-speed-value">1.0×</span>
                        <span class="switch-desc">全局响应倍率，同时作用于模型播放与追赶</span></label>
                    <input type="range" id="inp-mouse-motion-speed" min="0.5" max="2.0" step="0.1" value="1.0"
                           style="width: 100%;" oninput="updateMouseMotionSpeedLabel()" onchange="saveSettings()">
                </div>
                <div id="row-mouse-output-hz" class="form-group" style="margin: 8px 0 10px 30px;">
                    <label for="inp-mouse-output-hz">输出节拍：<span id="mouse-output-hz-value">250 Hz</span>
                        <span class="switch-desc">每秒向系统发多少次位移。真人 250 Hz 录制的中位空档 4.1 ms，120 Hz 的 8.3 ms 是结构性区别；想看 A/B 就拉回 120</span></label>
                    <input type="range" id="inp-mouse-output-hz" min="60" max="250" step="10" value="250"
                           style="width: 100%;" oninput="updateOutputHzLabel()" onchange="saveSettings()">
                </div>
                <div class="switch-row" style="margin-left: 30px;">
                    <div class="switch-label">
                        <label for="chk-mouse-relative">相对鼠标模式</label>
                        <span class="switch-desc">只发相对位移（MOUSEEVENTF_MOVE），不调用 SetCursorPos。可避开部分游戏的绝对坐标检测；代价是落点精度依赖系统指针设置 —— <b>需关闭 Windows「提高指针精确度」，指针速度保持默认 6/11</b>，否则加速度会把位移放大。默认关闭（沿用绝对坐标）</span>
                    </div>
                    <label class="toggle-switch">
                        <input type="checkbox" id="chk-mouse-relative" onchange="saveSettings()">
                        <span class="slider"></span>
                    </label>
                </div>
                <div id="row-mouse-target-filter" class="form-group" style="margin: 8px 0 10px 30px;">
                    <label for="inp-mouse-target-filter">目标低通：<span id="mouse-target-filter-value">关闭</span>
                        <span class="switch-desc">对识别目标做一阶平滑，去掉 16–50 fps 采样与框中心抖动带来的「抽」。想更平滑就开，想更准就关（默认关闭）</span></label>
                    <input type="range" id="inp-mouse-target-filter" min="0" max="160" step="10" value="0"
                           style="width: 100%;" oninput="updateTargetFilterLabel()" onchange="saveSettings()">
                </div>
                <div class="switch-row" style="margin-left: 30px;">
                    <div class="switch-label">
                        <label for="chk-mouse-pause">停—动节奏</label>
                        <span class="switch-desc">模拟人手「走一段停一下」：按泊松到达冻结输出（默认 0.4 次/秒 × 60 ms ≈ 7–9% 静止）。真人签名为 1.5 次/秒 × 80 ms；关闭 = 旧版连续伺服</span>
                    </div>
                    <label class="toggle-switch">
                        <input type="checkbox" id="chk-mouse-pause" checked onchange="updateMouseMotionControls(); saveSettings()">
                        <span class="slider"></span>
                    </label>
                </div>
                <div id="row-mouse-pause-rate" class="form-group" style="margin: 8px 0 10px 30px;">
                    <label for="inp-mouse-pause-rate">停顿频率：<span id="mouse-pause-rate-value">0.4 次/秒</span>
                        <span class="switch-desc">真人 1.5 次/秒。调高更像人，但离线代价是跟随误差 p50 +2.2 px / p90 +7.6 px</span></label>
                    <input type="range" id="inp-mouse-pause-rate" min="0" max="2" step="0.1" value="0.4"
                           style="width: 100%;" oninput="updatePauseRateLabel()" onchange="saveSettings()">
                </div>
                <div id="row-mouse-pause-ms" class="form-group" style="margin: 8px 0 10px 30px;">
                    <label for="inp-mouse-pause-ms">停顿时长中位：<span id="mouse-pause-ms-value">60 ms</span>
                        <span class="switch-desc">对数正态分布，实际 40–500 ms 之间（真人中位 80 ms、p90 205 ms）；落后超过 25 px 时不触发</span></label>
                    <input type="range" id="inp-mouse-pause-ms" min="40" max="200" step="10" value="60"
                           style="width: 100%;" oninput="updatePauseMsLabel()" onchange="saveSettings()">
                </div>
                <div class="switch-row" style="margin-left: 30px;">
                    <div class="switch-label">
                        <label for="chk-mouse-feedforward">速度前馈</label>
                        <span class="switch-desc">按目标速度提前 lead 抵消匀速段滞后；关闭即退回旧行为</span>
                    </div>
                    <label class="toggle-switch">
                        <input type="checkbox" id="chk-mouse-feedforward" checked onchange="updateMouseMotionControls(); saveSettings()">
                        <span class="slider"></span>
                    </label>
                </div>
                <div id="row-mouse-feedforward-lead" class="form-group" style="margin: 8px 0 10px 30px;">
                    <label for="inp-mouse-feedforward-lead">前馈提前量：<span id="mouse-feedforward-lead-value">60 ms</span>
                        <span class="switch-desc">离线扫描最优区间约 50–75 ms（默认 60）；实机建议按延迟拆解实测的 capture→result 校准</span></label>
                    <input type="range" id="inp-mouse-feedforward-lead" min="0" max="150" step="5" value="60"
                           style="width: 100%;" oninput="updateFeedforwardLeadLabel()" onchange="saveSettings()">
                </div>
                <div id="row-mouse-target-coast" class="form-group" style="margin: 8px 0 10px 30px;">
                    <label for="inp-mouse-target-coast">目标停更外推：<span id="mouse-target-coast-value">80 ms</span>
                        <span class="switch-desc">识别短暂丢失时按目标速度续推（位移上限 24 px）；0 为关闭</span></label>
                    <input type="range" id="inp-mouse-target-coast" min="0" max="200" step="10" value="80"
                           style="width: 100%;" oninput="updateTargetCoastLabel()" onchange="saveSettings()">
                </div>
                <div id="row-mouse-bezier-smooth" class="form-group" style="margin: 8px 0 10px 30px;">
                    <label for="inp-mouse-bezier-smooth">目标点平滑：<span id="mouse-bezier-smooth-value">40 ms</span>
                        <span class="switch-desc">对检测点做匀速模型滤波，压掉逐帧 ±1–2 px 抖动（观感更顺）；代价是急转/绕圈时略“松”，0 为关闭</span></label>
                    <input type="range" id="inp-mouse-bezier-smooth" min="0" max="120" step="10" value="40"
                           style="width: 100%;" oninput="updateBezierSmoothLabel()" onchange="saveSettings()">
                </div>
                <div id="row-mouse-bezier-settle" class="form-group" style="margin: 8px 0 10px 30px;">
                    <label for="inp-mouse-bezier-settle">贝塞尔贴脸死区：<span id="mouse-bezier-settle-value">3.0 px</span>
                        <span class="switch-desc">进入该半径且目标基本静止后吸附，消除 1 px 级追打抖动；0 为关闭（退回逐帧微修正），调大更稳但瞄准更粗</span></label>
                    <input type="range" id="inp-mouse-bezier-settle" min="0" max="8" step="0.5" value="3"
                           style="width: 100%;" oninput="updateBezierSettleLabel()" onchange="saveSettings()">
                </div>
                <div id="row-mouse-bezier-profile" class="form-group" style="margin: 8px 0 10px 30px;">
                    <label for="inp-mouse-bezier-profile">真人画像（可选）：
                        <span class="switch-desc">填 <code>human_profile.json</code> 的路径（相对项目根目录即可）。
                        启用后时长按菲茨拟合、弧度按实测弧偏、速度曲线按实测占比；留空=旧轨迹</span></label>
                    <input type="text" id="inp-mouse-bezier-profile" placeholder="outputs/human/rec_xxxx.profile.json"
                           style="width: 100%;" onchange="saveSettings()">
                </div>
                <div class="form-group" style="margin-top: 8px;">
                    <label for="inp-mouse-hotkey">暂停 / 恢复按键 (小游戏中按下停止，松开再按恢复)：</label>
                    <div style="display: flex; gap: 8px;">
                        <input type="text" id="inp-mouse-hotkey" placeholder="如 F7" value="F7">
                        <button class="btn-secondary" style="flex: initial; padding: 0 14px;" onclick="saveSettings()">保存</button>
                    </div>
                </div>
                <div style="margin-bottom: 12px; font-size: 0.8rem; display: flex; align-items: center; justify-content: space-between;">
                    <span style="color: var(--text-secondary);">当前鼠标状态:</span>
                    <span id="pill-mouse-status" class="status-pill pill-off">未启用</span>
                </div>

                <!-- 结束自动回放录制 -->
                <div class="switch-row">
                    <div class="switch-label">
                        <span>小游戏结束后自动录像</span>
                        <span class="switch-desc">内置环形缓存直录 MP4 或触发外部回放热键</span>
                    </div>
                    <label class="toggle-switch">
                        <input type="checkbox" id="chk-replay-record" onchange="updateReplayRecordControls(); saveSettings()">
                        <span class="slider"></span>
                    </label>
                </div>
                <div class="form-group" style="margin-top: 8px; margin-bottom: 6px;">
                    <label for="sel-replay-mode">录像方式：</label>
                    <select id="sel-replay-mode" onchange="updateReplayRecordControls(); saveSettings()" style="width: 100%; background: var(--bg-primary); border: 1px solid var(--border); border-radius: 6px; padding: 8px 10px; color: var(--text-primary); font-size: 0.85rem;">
                        <option value="builtin">内置采集直录 MP4（内存环形缓存，无 HUD 遮挡）</option>
                        <option value="hotkey">外部热键触发（如 N 卡 Alt+F10）</option>
                    </select>
                </div>
                <div id="replay-builtin-group" style="display: grid; grid-template-columns: 1fr 1fr; gap: 8px; margin-top: 6px; margin-bottom: 6px;">
                    <div class="form-group" style="margin-bottom: 0;">
                        <label for="inp-replay-buffer-s">缓存时长 (秒，默认 19)：</label>
                        <input type="number" id="inp-replay-buffer-s" min="5" max="60" step="1" value="19" onchange="saveSettings()">
                    </div>
                    <div class="form-group" style="margin-bottom: 0;">
                        <label for="inp-replay-max-keep">最多保留文件数 (0=不限)：</label>
                        <input type="number" id="inp-replay-max-keep" min="0" max="200" step="1" value="20" onchange="saveSettings()">
                    </div>
                </div>
                <div id="replay-hotkey-group" class="form-group" style="margin-top: 8px; margin-bottom: 6px; display: none;">
                    <label for="inp-replay-hotkey">即时回放按键 (N卡默认 Alt+F10)：</label>
                    <div style="display: flex; gap: 8px;">
                        <input type="text" id="inp-replay-hotkey" placeholder="如 Alt+F10" value="Alt+F10">
                        <button class="btn-secondary" style="flex: initial; padding: 0 14px;" onclick="saveSettings()">保存</button>
                    </div>
                </div>

                <div class="btn-group" style="margin-top: 14px;">
                    <button class="btn-danger" onclick="shutdownServer()">关闭后台服务进程</button>
                </div>
            </div>

            <!-- 运行遥测指标 -->
            <div class="card">
                <h2>运行状态指标</h2>
                <div class="metric-list">
                    <div class="metric-row">
                        <span class="metric-label">程序版本</span>
                        <span id="val-version" class="metric-value" style="color: #38bdf8; font-size: 0.82rem;">v2.5.0-SmoothDamped-UncappedFPS</span>
                    </div>
                    <div class="metric-row">
                        <span class="metric-label">算法处理 FPS</span>
                        <span id="val-fps" class="metric-value">0.0</span>
                    </div>
                    <div class="metric-row">
                        <span class="metric-label">抓帧 FPS</span>
                        <span id="val-capture-fps" class="metric-value">0.0</span>
                    </div>
                    <div class="metric-row">
                        <span class="metric-label">预览 FPS</span>
                        <span id="val-preview-fps" class="metric-value">0.0</span>
                    </div>
                    <div class="metric-row">
                        <span class="metric-label">采集架构</span>
                        <span id="val-backend" class="metric-value">--</span>
                    </div>
                    <div class="metric-row">
                        <span class="metric-label">检测状态</span>
                        <span id="val-state" class="metric-value">IDLE</span>
                    </div>
                    <div class="metric-row">
                        <span class="metric-label">真图形类型</span>
                        <span id="val-shape" class="metric-value" style="color: #38bdf8;">None</span>
                    </div>
                    <div class="metric-row">
                        <span class="metric-label">小游戏区域 (ROI)</span>
                        <span id="val-box" class="metric-value">None</span>
                    </div>
                    <div class="metric-row">
                        <span class="metric-label">预测真图形中心</span>
                        <span id="val-center" class="metric-value" style="color: #ef4444;">None</span>
                    </div>
                    <div class="metric-row">
                        <span class="metric-label">运动差分质心</span>
                        <span id="val-diff" class="metric-value" style="color: #eab308;">None</span>
                    </div>
                    <div class="metric-row">
                        <span class="metric-label">鼠标物理屏幕</span>
                        <span id="val-mouse-target" class="metric-value" style="color: #4ade80;">--</span>
                    </div>
                    <div class="metric-row">
                        <span class="metric-label">小游戏捕获帧数</span>
                        <span id="val-session" class="metric-value">0</span>
                    </div>
                    <div class="metric-row">
                        <span class="metric-label">误锁扰动测试</span>
                        <span id="val-false-lock" class="metric-value" style="color: #94a3b8;">正常</span>
                    </div>
                </div>
            </div>

            <!-- 小游戏日志导出面板 -->
            <div class="card">
                <h2>
                    <span>识别轨迹日志</span>
                    <button class="btn-secondary" style="padding: 3px 8px; font-size: 0.75rem; flex: initial;" onclick="fetchLogs()">刷新</button>
                </h2>
                <div id="session-container" class="session-list">
                    <div style="color: var(--text-secondary); font-size: 0.85rem; text-align: center; padding: 20px 0;">
                        等待小游戏触发后自动记录...
                    </div>
                </div>
            </div>
        </div>
    </div>

    <script>
        let currentSettings = {};

        async function fetchWindows() {
            try {
                const res = await fetch('/api/windows');
                const list = await res.json();
                const sel = document.getElementById('window-select');
                const currentVal = sel.value;
                sel.innerHTML = '';
                list.forEach(w => {
                    const opt = document.createElement('option');
                    opt.value = w.hwnd;
                    opt.textContent = `${w.title} (${w.width}x${w.height})`;
                    if (w.hwnd == currentVal) opt.selected = true;
                    sel.appendChild(opt);
                });
            } catch(e) {
                console.error(e);
            }
        }

        async function bindWindow() {
            const sel = document.getElementById('window-select');
            const hwnd = parseInt(sel.value);
            const title = sel.options[sel.selectedIndex]?.text || '';
            if (!hwnd) return;
            try {
                await fetch('/api/bind', {
                    method: 'POST',
                    headers: {'Content-Type': 'application/json'},
                    body: JSON.stringify({ hwnd: hwnd, title: title })
                });
            } catch(e) {
                alert('绑定窗口失败: ' + e);
            }
        }

        function updateBoxControls() {
            const enabled = document.getElementById('chk-show-boxes').checked;
            document.getElementById('chk-show-decoys').disabled = !enabled;
            const row = document.getElementById('row-show-decoys');
            row.style.opacity = enabled ? '1' : '0.45';
            row.setAttribute('aria-disabled', String(!enabled));
        }

        function updateMouseMotionSpeedLabel() {
            const slider = document.getElementById('inp-mouse-motion-speed');
            document.getElementById('mouse-motion-speed-value').textContent = `${Number(slider.value).toFixed(1)}×`;
        }

        function updateOutputHzLabel() {
            const value = Number(document.getElementById('inp-mouse-output-hz').value) || 120;
            document.getElementById('mouse-output-hz-value').textContent = `${value} Hz`;
        }

        function updateRemoteControls() {
            const on = document.getElementById('chk-remote-override').checked;
            ['row-remote-host', 'row-remote-template', 'row-remote-params'].forEach(id => {
                const el = document.getElementById(id);
                if (el) el.style.display = on ? '' : 'none';
            });
            const damping = Number(document.getElementById('inp-remote-damping').value) || 0.72;
            const label = document.getElementById('remote-damping-value');
            if (label) label.textContent = damping.toFixed(2);
        }

        function updatePauseRateLabel() {
            const value = Number(document.getElementById('inp-mouse-pause-rate').value) || 0;
            document.getElementById('mouse-pause-rate-value').textContent =
                value === 0 ? '关闭' : `${value.toFixed(1)} 次/秒`;
        }

        function updatePauseMsLabel() {
            const value = Number(document.getElementById('inp-mouse-pause-ms').value) || 0;
            document.getElementById('mouse-pause-ms-value').textContent = `${value} ms`;
        }

        function updateMouseMotionControls() {
            const enabled = document.getElementById('chk-mouse-humanized').checked;
            const backendRow = document.getElementById('row-mouse-motion-backend');
            const speedRow = document.getElementById('row-mouse-motion-speed');
            const ffLeadRow = document.getElementById('row-mouse-feedforward-lead');
            const coastRow = document.getElementById('row-mouse-target-coast');
            const settleRow = document.getElementById('row-mouse-bezier-settle');
            const smoothRow = document.getElementById('row-mouse-bezier-smooth');
            document.getElementById('sel-mouse-motion-backend').disabled = !enabled;
            document.getElementById('inp-mouse-motion-speed').disabled = !enabled;
            const ffVisible = enabled;
            document.getElementById('chk-mouse-feedforward').disabled = !ffVisible;
            document.getElementById('inp-mouse-feedforward-lead').disabled = !ffVisible;
            document.getElementById('inp-mouse-target-coast').disabled = !ffVisible;
            ffLeadRow.style.display = ffVisible ? '' : 'none';
            coastRow.style.display = ffVisible ? '' : 'none';
            const settleVisible = enabled;
            document.getElementById('inp-mouse-bezier-settle').disabled = !settleVisible;
            settleRow.style.display = settleVisible ? '' : 'none';
            document.getElementById('inp-mouse-bezier-smooth').disabled = !settleVisible;
            smoothRow.style.display = settleVisible ? '' : 'none';
            const profileRow = document.getElementById('row-mouse-bezier-profile');
            if (profileRow) {
                document.getElementById('inp-mouse-bezier-profile').disabled = !settleVisible;
                profileRow.style.display = settleVisible ? '' : 'none';
            }
            // 输出节拍与停顿节奏对所有后端都生效（它们是输出层，不是轨迹层）。
            const outputRow = document.getElementById('row-mouse-output-hz');
            document.getElementById('inp-mouse-output-hz').disabled = !enabled;
            if (outputRow) outputRow.style.display = enabled ? '' : 'none';
            const pauseOn = enabled && document.getElementById('chk-mouse-pause').checked;
            document.getElementById('chk-mouse-pause').disabled = !enabled;
            document.getElementById('inp-mouse-pause-rate').disabled = !pauseOn;
            document.getElementById('inp-mouse-pause-ms').disabled = !pauseOn;
            const pauseRateRow = document.getElementById('row-mouse-pause-rate');
            const pauseMsRow = document.getElementById('row-mouse-pause-ms');
            if (pauseRateRow) pauseRateRow.style.display = pauseOn ? '' : 'none';
            if (pauseMsRow) pauseMsRow.style.display = pauseOn ? '' : 'none';
            for (const row of [backendRow, speedRow, outputRow]) {
                row.style.opacity = enabled ? '1' : '0.45';
                row.setAttribute('aria-disabled', String(!enabled));
            }
        }

        function updateFeedforwardLeadLabel() {
            const value = Number(document.getElementById('inp-mouse-feedforward-lead').value) || 0;
            document.getElementById('mouse-feedforward-lead-value').textContent = value + ' ms';
        }

        function updateBezierSmoothLabel() {
            const value = Number(document.getElementById('inp-mouse-bezier-smooth').value) || 0;
            document.getElementById('mouse-bezier-smooth-value').textContent = value === 0 ? '关闭' : (value + ' ms');
        }

        function updateBezierSettleLabel() {
            const value = Number(document.getElementById('inp-mouse-bezier-settle').value) || 0;
            document.getElementById('mouse-bezier-settle-value').textContent = value === 0 ? '关闭' : (value.toFixed(1) + ' px');
        }

        function updateTargetCoastLabel() {
            const value = Number(document.getElementById('inp-mouse-target-coast').value) || 0;
            document.getElementById('mouse-target-coast-value').textContent = value === 0 ? '关闭' : (value + ' ms');
        }

        function updateTargetFilterLabel() {
            const value = Number(document.getElementById('inp-mouse-target-filter').value) || 0;
            document.getElementById('mouse-target-filter-value').textContent = value === 0 ? '关闭' : (value + ' ms');
        }

        function updateMouseBackendStatus(runtime) {
            const elem = document.getElementById('mouse-backend-status');
            if (!elem) return;
            const labels = { bezier: 'HumanCursor 贝塞尔' };
            if (!runtime) {
                elem.style.color = 'var(--text-secondary)';
                elem.textContent = '等待轨迹运行状态';
            } else if (runtime.error) {
                elem.style.color = '#f87171';
                elem.textContent = `轨迹后端异常：${runtime.error}`;
            } else {
                elem.style.color = 'var(--text-secondary)';
                const hz = runtime.output_hz ? `；节拍 ${runtime.output_hz} Hz` : '';
                const pause = runtime.pause_enabled
                    ? `；停顿 ${runtime.pause_count || 0} 次 / ${Number(runtime.pause_seconds || 0).toFixed(1)} s`
                    : '；停顿关闭';
                elem.textContent = `选择：${labels[runtime.selected] || runtime.selected}；执行：${labels[runtime.active] || runtime.active}${hz}${pause}`;
            }
        }

        async function loadSettings() {
            try {
                const res = await fetch('/api/settings');
                const data = await res.json();
                currentSettings = data;
                document.getElementById('chk-show-boxes').checked = (data.show_detection_boxes !== false);
                document.getElementById('chk-show-decoys').checked = (data.show_decoy_boxes !== false);
                updateBoxControls();
                document.getElementById('chk-mouse-control').checked = !!data.mouse_control_enabled;
                document.getElementById('chk-mouse-humanized').checked = (data.mouse_humanized_enabled !== false);
                document.getElementById('sel-mouse-motion-backend').value = 'bezier';
                updateMouseBackendStatus(data.mouse_motion);
                const motionSpeed = Number(data.mouse_motion_speed);
                document.getElementById('inp-mouse-motion-speed').value = Number.isFinite(motionSpeed) ? Math.max(0.5, Math.min(2.0, motionSpeed)) : 1.0;
                updateMouseMotionSpeedLabel();
                const outputHz = Number(data.mouse_output_hz);
                document.getElementById('inp-mouse-output-hz').value = Number.isFinite(outputHz) ? Math.max(60, Math.min(250, outputHz)) : 250;
                updateOutputHzLabel();
                document.getElementById('chk-mouse-pause').checked = (data.mouse_pause_enabled !== false);
                document.getElementById('chk-mouse-relative').checked = (data.mouse_relative_mode === true);
                document.getElementById('chk-remote-override').checked = (data.remote_override_enabled === true);
                const rHost = document.getElementById('inp-remote-host');
                if (rHost && document.activeElement !== rHost) rHost.value = String(data.remote_override_host ?? '127.0.0.1');
                const rPort = document.getElementById('inp-remote-port');
                if (rPort && document.activeElement !== rPort) rPort.value = Number(data.remote_override_port) || 24910;
                const rTpl = document.getElementById('inp-remote-template');
                if (rTpl && document.activeElement !== rTpl) rTpl.value = String(data.remote_cursor_template ?? '');
                const rDamp = Number(data.remote_damping);
                document.getElementById('inp-remote-damping').value = Number.isFinite(rDamp) ? Math.max(0.4, Math.min(0.9, rDamp)) : 0.72;
                updateRemoteControls();
                const pauseRate = Number(data.mouse_pause_rate_hz);
                document.getElementById('inp-mouse-pause-rate').value = Number.isFinite(pauseRate) ? Math.max(0, Math.min(2, pauseRate)) : 0.4;
                updatePauseRateLabel();
                const pauseMs = Number(data.mouse_pause_ms);
                document.getElementById('inp-mouse-pause-ms').value = Number.isFinite(pauseMs) ? Math.max(40, Math.min(200, pauseMs)) : 60;
                updatePauseMsLabel();
                document.getElementById('chk-mouse-feedforward').checked = (data.mouse_feedforward_enabled !== false);
                const ffLead = Number(data.mouse_feedforward_lead_ms);
                document.getElementById('inp-mouse-feedforward-lead').value = Number.isFinite(ffLead) ? Math.max(0, Math.min(150, ffLead)) : 60;
                const smoothMs = Number(data.mouse_target_smooth_ms);
                document.getElementById('inp-mouse-bezier-smooth').value = Number.isFinite(smoothMs) ? Math.max(0, Math.min(120, smoothMs)) : 40;
                updateBezierSmoothLabel();
                const settlePx = Number(data.mouse_bezier_settle_px);
                document.getElementById('inp-mouse-bezier-settle').value = Number.isFinite(settlePx) ? Math.max(0, Math.min(8, settlePx)) : 3;
                updateBezierSettleLabel();
                const profileInput = document.getElementById('inp-mouse-bezier-profile');
                if (profileInput && document.activeElement !== profileInput) {
                    profileInput.value = String(data.mouse_bezier_profile ?? '');
                }
                updateFeedforwardLeadLabel();
                const coastMs = Number(data.mouse_target_coast_ms);
                document.getElementById('inp-mouse-target-coast').value = Number.isFinite(coastMs) ? Math.max(0, Math.min(200, coastMs)) : 80;
                const filterMs = Number(data.mouse_target_filter_ms);
                document.getElementById('inp-mouse-target-filter').value = Number.isFinite(filterMs) ? Math.max(0, Math.min(160, filterMs)) : 0;
                updateTargetFilterLabel();
                updateTargetCoastLabel();
                updateMouseMotionControls();
                document.getElementById('inp-mouse-hotkey').value = data.mouse_interrupt_hotkey || 'F7';
                document.getElementById('chk-replay-record').checked = (data.replay_record_enabled !== false);
                document.getElementById('sel-replay-mode').value = (data.replay_record_mode === 'hotkey') ? 'hotkey' : 'builtin';
                const bufSec = Number(data.replay_buffer_seconds);
                document.getElementById('inp-replay-buffer-s').value = Number.isFinite(bufSec) ? Math.max(5, Math.min(60, bufSec)) : 19;
                const maxKeep = Number(data.replay_max_keep);
                document.getElementById('inp-replay-max-keep').value = Number.isFinite(maxKeep) ? Math.max(0, Math.min(200, maxKeep)) : 20;
                document.getElementById('inp-replay-hotkey').value = data.replay_hotkey || 'Alt+F10';
                updateReplayRecordControls();
            } catch(e) {
                console.error(e);
            }
        }

        function updateReplayRecordControls() {
            const enabled = document.getElementById('chk-replay-record').checked;
            const mode = document.getElementById('sel-replay-mode').value || 'builtin';
            document.getElementById('sel-replay-mode').disabled = !enabled;
            document.getElementById('replay-builtin-group').style.display = (enabled && mode === 'builtin') ? 'grid' : 'none';
            document.getElementById('replay-hotkey-group').style.display = (enabled && mode === 'hotkey') ? 'block' : 'none';
        }

        async function saveSettings() {
            const payload = {
                show_detection_boxes: document.getElementById('chk-show-boxes').checked,
                show_decoy_boxes: document.getElementById('chk-show-decoys').checked,
                mouse_control_enabled: document.getElementById('chk-mouse-control').checked,
                mouse_interrupt_hotkey: document.getElementById('inp-mouse-hotkey').value.trim() || 'F7',
                mouse_humanized_enabled: document.getElementById('chk-mouse-humanized').checked,
                mouse_motion_backend: document.getElementById('sel-mouse-motion-backend').value,
                mouse_motion_speed: Math.max(0.5, Math.min(2.0, Number(document.getElementById('inp-mouse-motion-speed').value) || 1.0)),
                mouse_output_hz: Math.max(60, Math.min(250, Number(document.getElementById('inp-mouse-output-hz').value) || 250)),
                mouse_pause_enabled: document.getElementById('chk-mouse-pause').checked,
                mouse_relative_mode: document.getElementById('chk-mouse-relative').checked,
                remote_override_enabled: document.getElementById('chk-remote-override').checked,
                remote_override_host: (document.getElementById('inp-remote-host').value || '127.0.0.1').trim(),
                remote_override_port: Math.max(1, Math.min(65535, Number(document.getElementById('inp-remote-port').value) || 24910)),
                remote_cursor_template: (document.getElementById('inp-remote-template').value || '').trim(),
                remote_damping: Number(document.getElementById('inp-remote-damping').value) || 0.72,
                mouse_pause_rate_hz: Math.max(0, Math.min(2, Number(document.getElementById('inp-mouse-pause-rate').value) || 0)),
                mouse_pause_ms: Math.max(40, Math.min(200, Number(document.getElementById('inp-mouse-pause-ms').value) || 60)),
                mouse_feedforward_enabled: document.getElementById('chk-mouse-feedforward').checked,
                mouse_feedforward_lead_ms: Math.max(0, Math.min(150, Number(document.getElementById('inp-mouse-feedforward-lead').value) || 0)),
                mouse_bezier_settle_px: Math.max(0, Math.min(8, Number(document.getElementById('inp-mouse-bezier-settle').value) || 0)),
                mouse_target_smooth_ms: Math.max(0, Math.min(120, Number(document.getElementById('inp-mouse-bezier-smooth').value) || 0)),
                mouse_bezier_profile: String(document.getElementById('inp-mouse-bezier-profile').value || '').trim(),
                mouse_target_coast_ms: Math.max(0, Math.min(200, Number(document.getElementById('inp-mouse-target-coast').value) || 0)),
                mouse_target_filter_ms: Math.max(0, Math.min(160, Number(document.getElementById('inp-mouse-target-filter').value) || 0)),
                replay_record_enabled: document.getElementById('chk-replay-record').checked,
                replay_record_mode: document.getElementById('sel-replay-mode').value || 'builtin',
                replay_buffer_seconds: Math.max(5, Math.min(60, Number(document.getElementById('inp-replay-buffer-s').value) || 19)),
                replay_max_keep: Math.max(0, Math.min(200, Number(document.getElementById('inp-replay-max-keep').value) || 0)),
                replay_hotkey: document.getElementById('inp-replay-hotkey').value.trim() || 'Alt+F10'
            };
            try {
                const res = await fetch('/api/settings', {
                    method: 'POST',
                    headers: {'Content-Type': 'application/json'},
                    body: JSON.stringify(payload)
                });
                const data = await res.json();
                if (data.status === 'ok') {
                    currentSettings = data.settings;
                }
            } catch(e) {
                alert('保存设置失败: ' + e);
            }
        }

        function getFalseLockParams() {
            let dur = parseFloat(document.getElementById('inp-fl-duration').value);
            let dist = parseFloat(document.getElementById('inp-fl-distance').value);
            if (isNaN(dur) || dur <= 0) dur = 1.0;
            if (isNaN(dist) || dist <= 0) dist = 200.0;
            dur = Math.max(0.1, Math.min(10.0, Math.round(dur * 10) / 10));
            dist = Math.max(20.0, Math.min(800.0, Math.round(dist)));
            return { duration: dur, distance: dist };
        }

        function updateFalseLockButtonText() {
            const btnText = document.getElementById('btn-false-lock-text');
            if (!btnText) return;
            const btn = document.getElementById('btn-false-lock');
            if (btn && btn.disabled && btnText.textContent.includes('注入中')) return;
            const { duration, distance } = getFalseLockParams();
            btnText.textContent = `⚡ 注入人为随机误锁 (t=${duration.toFixed(1)}s, l=${distance.toFixed(0)}px)`;
            try {
                localStorage.setItem('fl_duration', duration);
                localStorage.setItem('fl_distance', distance);
            } catch(e) {}
        }

        function applyFalseLockPreset(dur, dist) {
            document.getElementById('inp-fl-duration').value = dur;
            document.getElementById('inp-fl-distance').value = dist;
            updateFalseLockButtonText();
        }

        function initFalseLockControls() {
            try {
                const savedDur = localStorage.getItem('fl_duration');
                const savedDist = localStorage.getItem('fl_distance');
                if (savedDur) document.getElementById('inp-fl-duration').value = savedDur;
                if (savedDist) document.getElementById('inp-fl-distance').value = savedDist;
            } catch(e) {}
            updateFalseLockButtonText();
        }

        async function injectFalseLock() {
            const btn = document.getElementById('btn-false-lock');
            const btnText = document.getElementById('btn-false-lock-text');
            const msg = document.getElementById('false-lock-msg');
            const { duration, distance } = getFalseLockParams();

            btn.disabled = true;
            btn.style.opacity = '0.7';
            msg.style.color = '#fbbf24';
            msg.textContent = `正在发送误锁指令 (t=${duration.toFixed(1)}s, l=${distance.toFixed(0)}px)...`;
            try {
                const res = await fetch('/api/false_lock', {
                    method: 'POST',
                    headers: {'Content-Type': 'application/json'},
                    body: JSON.stringify({ duration: duration, distance: distance })
                });
                const data = await res.json();
                if (data.status === 'ok') {
                    msg.style.color = '#22c55e';
                    msg.textContent = data.message;
                    let rem = data.duration || duration;
                    if (btnText) btnText.textContent = `⏳ 误锁注入中 (${rem.toFixed(1)}s)...`;
                    const timer = setInterval(() => {
                        rem -= 0.1;
                        if (rem <= 0.05) {
                            clearInterval(timer);
                            btn.disabled = false;
                            btn.style.opacity = '1';
                            updateFalseLockButtonText();
                            msg.style.color = '#38bdf8';
                            msg.textContent = `误锁已释放，算法正在自愈复锁！(偏离: ${data.distance || distance}px, 角度: ${data.angle_deg || 0}°)`;
                            setTimeout(() => { if (msg.textContent.includes('自愈复锁')) msg.textContent = ''; }, 4000);
                        } else {
                            if (btnText) btnText.textContent = `⏳ 误锁注入中 (${rem.toFixed(1)}s)...`;
                        }
                    }, 100);
                } else {
                    msg.style.color = '#f97316';
                    msg.textContent = data.message || '注入失败';
                    btn.disabled = false;
                    btn.style.opacity = '1';
                    updateFalseLockButtonText();
                    setTimeout(() => { if (msg.textContent === data.message) msg.textContent = ''; }, 4000);
                }
            } catch(e) {
                msg.style.color = '#ef4444';
                msg.textContent = '请求异常: ' + e;
                btn.disabled = false;
                btn.style.opacity = '1';
                updateFalseLockButtonText();
            }
        }

        async function shutdownServer() {
            if (!confirm('确认要关闭后台 Web 服务进程吗？关闭后需重新运行启动脚本。')) {
                return;
            }
            try {
                await fetch('/api/shutdown', { method: 'POST' });
                alert('服务已关闭，页面即将断开连接。');
                window.close();
            } catch(e) {
                alert('服务已关闭');
            }
        }

        async function selectLocalModel(usePath = false) {
            try {
                const body = usePath ? {path: document.getElementById('model-path').value.trim()} : {};
                const res = await fetch('/api/model/select', {method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify(body)});
                const data = await res.json();
                if (!res.ok) throw new Error(data.error || '无法选择模型');
                document.getElementById('model-selection-panel').dataset.requested = 'true';
                if (usePath) document.getElementById('model-path').value = '';
                await updateStatus();
            } catch(e) { alert('模型选择失败：' + e.message); }
        }

        let identityReloadSubmitting = false;
        let identityReloadPendingId = null;
        let identityReloadError = '';
        let identityReloadDeadline = 0;

        function setIdentityControlsDisabled(disabled) {
            for (const id of ['btn-identity-pick', 'btn-identity-load', 'identity-path']) {
                document.getElementById(id).disabled = disabled;
            }
        }

        async function selectIdentityModel(usePath = false) {
            const body = usePath ? {path: document.getElementById('identity-path').value.trim()} : {};
            return requestIdentityModel('/api/identity/select', body, usePath);
        }

        async function requestIdentityModel(url, body = {}, clearPath = false) {
            if (identityReloadSubmitting || identityReloadPendingId !== null) return;
            identityReloadSubmitting = true;
            identityReloadError = '';
            const result = document.getElementById('identity-selection-result');
            setIdentityControlsDisabled(true);
            result.textContent = '正在提交权重加载请求…';
            result.style.color = '#fef3c7';
            const controller = new AbortController();
            const timer = setTimeout(() => controller.abort(), 8000);
            try {
                const res = await fetch(url, {method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify(body), signal: controller.signal, cache: 'no-store'});
                const data = await res.json();
                if (!res.ok) throw new Error(data.error || '无法重新加载身份权重');
                if (!Number.isInteger(data.request_id)) throw new Error('后台版本未更新，请重启网页服务后刷新页面。');
                identityReloadPendingId = data.request_id;
                // Native file selection may stay open as long as the user needs.
                identityReloadDeadline = 0;
                document.getElementById('identity-selection-panel').dataset.requested = 'true';
                if (clearPath) document.getElementById('identity-path').value = '';
                result.textContent = '请求已接收，正在读取并校验当前 JSON…';
                identityReloadSubmitting = false;
                await updateStatus();
            } catch(e) {
                identityReloadPendingId = null;
                identityReloadError = e.name === 'AbortError' ? '重载请求超时，请检查网页服务。' : '重载请求失败：' + e.message;
                result.textContent = identityReloadError;
                result.style.color = '#fca5a5';
                setIdentityControlsDisabled(false);
            } finally {
                clearTimeout(timer);
                identityReloadSubmitting = false;
            }
        }

        function updateIdentityStatus(data) {
            const model = data.identity_model || {};
            const result = document.getElementById('identity-selection-result');
            if (identityReloadPendingId !== null) {
                if ((model.completed_request_id || 0) >= identityReloadPendingId) {
                    identityReloadPendingId = null;
                } else if (model.phase === 'selecting') {
                    identityReloadDeadline = 0;
                } else if (!identityReloadDeadline) {
                    identityReloadDeadline = Date.now() + 10000;
                } else if (Date.now() > identityReloadDeadline) {
                    identityReloadPendingId = null;
                    identityReloadError = '尚未收到重载结果，请检查后台是否仍在运行。';
                }
            }
            const pending = identityReloadSubmitting || identityReloadPendingId !== null || !!model.busy;
            if (identityReloadError) {
                result.textContent = identityReloadError;
                result.style.color = '#fca5a5';
            } else if (pending) {
                result.textContent = identityReloadSubmitting ? '正在提交权重加载请求…' :
                    model.phase === 'selecting' ? '请在运行服务器的电脑上选择 JSON 文件；取消会保留原权重。' : '正在读取并校验 JSON…';
                result.style.color = '#fef3c7';
            } else if (model.completed_request_id > 0) {
                result.textContent = model.last_message + (model.last_completed_at ? ' 完成时间：' + model.last_completed_at : '');
                result.style.color = model.last_result === 'success' ? '#86efac' : model.last_result === 'cancelled' ? '#cbd5e1' : '#fca5a5';
            } else {
                result.textContent = model.last_loaded_at ? '最近加载时间：' + model.last_loaded_at : '尚未成功加载身份权重。';
                result.style.color = model.ready ? '#86efac' : '#fca5a5';
            }
            let message = model.ready ? '身份评分权重已加载。' : '身份评分权重不可用，识别已暂停。';
            if (model.busy) message += ' 正在重新加载，请稍候。';
            if (model.error) message += (model.ready ? ' 重新加载失败，继续使用已加载的权重：' : ' 加载错误：') + model.error;
            message += ' 文件：' + (model.path || 'identity_motion_v1.json');
            document.getElementById('identity-message').textContent = message;
            updateSelectionPanel('identity', {...model, busy: pending});
            setIdentityControlsDisabled(pending || ['ACTIVE', 'COUNTDOWN'].includes(data.state));
            document.getElementById('btn-identity-pick').textContent = model.phase === 'selecting' ? '等待选择 JSON…' : '选择本地 .json 文件';
        }

        function updateSelectionPanel(kind, model) {
            const panel = document.getElementById(kind + '-selection-panel');
            const ready = !!model.ready;
            const busy = !!model.busy;
            const wasBusy = panel.dataset.busy === 'true';
            const signature = JSON.stringify([model.path || '', model.sha256 || '', model.last_loaded_at || '', !!model.manually_selected]);
            panel.classList.toggle('is-ready', ready);
            const title = kind === 'model' ? 'YOLO 模型选择' : '身份权重选择';
            document.getElementById(kind + '-selection-summary').textContent = title +
                (ready ? ' · 已加载 · ' + (model.path || '当前文件') : ' · 未加载') + (busy ? ' · 正在选择或加载…' : '');
            // Collapse only on load completion/change, so polling never closes
            // a loaded panel that the user deliberately expanded to change files.
            if (ready && !busy && !model.error && (panel.dataset.ready !== 'true' ||
                signature !== panel.dataset.signature || wasBusy || panel.dataset.requested === 'true')) {
                panel.open = false;
            } else if ((!ready && panel.dataset.ready !== 'false') || (busy && !wasBusy) ||
                       (model.error && model.error !== panel.dataset.error)) {
                panel.open = true;
            }
            if (!busy) panel.dataset.requested = 'false';
            panel.dataset.ready = String(ready);
            panel.dataset.busy = String(busy);
            panel.dataset.signature = signature;
            panel.dataset.error = model.error || '';
        }

        function updateLoadWarning(data) {
            const missing = [];
            for (const [title, model] of [['YOLO 模型', data.model || {}], ['身份评分权重', data.identity_model || {}]]) {
                if (!model.ready) missing.push(title + '未加载。' + (model.busy ? '正在选择或校验文件。' : '') +
                    (model.error ? '加载提示：' + model.error : ''));
            }
            const banner = document.getElementById('load-warning');
            banner.hidden = missing.length === 0;
            banner.textContent = missing.join(' ') + (missing.length ? ' 识别已暂停，请在下方选择有效文件。' : '');
        }

        function updateModelStatus(data) {
            const model = data.model || {};
            const disabled = !!model.busy || ['ACTIVE', 'COUNTDOWN'].includes(data.state);
            document.getElementById('btn-model-pick').disabled = disabled;
            document.getElementById('btn-model-load').disabled = disabled;
            const current = model.ready ? '当前模型：' + model.path : '尚无可用模型，识别暂停。';
            let message = model.manually_selected ? '已选择本地 PT 模型。' : '';
            if (!model.manually_selected && model.ready) message += ' 当前使用' + (model.source === 'environment' ? '环境变量指定的模型。' : '包内默认模型。');
            if (model.busy) message += model.phase === 'selecting' ? ' 请在本机文件选择窗口中选择文件。' : ' 正在加载并验证模型，请稍候。';
            document.getElementById('model-message').textContent = message + ' ' + current + (model.error ? ' 加载提示：' + model.error : '');
            updateSelectionPanel('model', model);
            const coverage = data.initial_target_coverage;
            document.getElementById('model-coverage').textContent = coverage?.model_missing_target_suspected
                ? '开局白色目标持续未被 YOLO 匹配，模型可能未覆盖该图形；已记录日志。OpenCV 回退尚未启用。'
                : coverage?.status === 'insufficient_evidence' ? '开局白色目标可见证据不足，无法判断模型是否覆盖该图形。' : '';
        }

        async function updateStatus() {
            try {
                const res = await fetch('/api/status', {cache: 'no-store'});
                const data = await res.json();
                updateModelStatus(data);
                updateIdentityStatus(data);
                updateLoadWarning(data);
                
                if (data.version) {
                    const identity = data.runtime;
                    const label = identity ? `${data.algorithm_version} | ${identity.code_sha256.slice(0, 12)} | ${identity.instance_id.slice(0, 8)}` : data.version;
                    const vElem = document.getElementById('val-version');
                    if (vElem) vElem.textContent = label;
                    const bElem = document.getElementById('app-version-badge');
                    if (bElem) bElem.textContent = label;
                }
                if (data.build_time) {
                    const btElem = document.getElementById('build-time-tag');
                    if (btElem) btElem.textContent = 'Build: ' + data.build_time;
                }

                document.getElementById('val-fps').textContent = (data.performance?.processing_fps ?? data.fps).toFixed(1);
                document.getElementById('val-capture-fps').textContent = data.fps.toFixed(1);
                document.getElementById('val-preview-fps').textContent = (data.performance?.preview_fps ?? 0).toFixed(1);
                document.getElementById('val-backend').textContent = data.capture_mode;
                document.getElementById('val-state').textContent = data.state;
                document.getElementById('val-shape').textContent = data.target_shape;
                document.getElementById('val-session').textContent = data.session_frames;
                
                if (data.detected_box) {
                    const [bx, by, bw, bh] = data.detected_box;
                    document.getElementById('val-box').textContent = `[${bx},${by} ${bw}x${bh}]`;
                } else {
                    document.getElementById('val-box').textContent = 'None';
                }

                if (data.predicted_center) {
                    const [cx, cy] = data.predicted_center;
                    document.getElementById('val-center').textContent = `(${cx}, ${cy})`;
                } else {
                    document.getElementById('val-center').textContent = 'None';
                }

                if (data.diff_center) {
                    const [dx, dy] = data.diff_center;
                    document.getElementById('val-diff').textContent = `(${dx}, ${dy})`;
                } else {
                    document.getElementById('val-diff').textContent = 'None';
                }

                const badge = document.getElementById('global-status-badge');
                if (!data.recognition_ready) {
                    badge.className = 'badge badge-warning';
                    badge.textContent = 'STATUS: 模型或身份权重未就绪（识别暂停）';
                } else if (data.state === 'ACTIVE') {
                    badge.className = 'badge badge-tracking';
                    badge.textContent = 'STATUS: 小游戏运行中 (ACTIVE - 正在记录日志)';
                } else if (data.state === 'COUNTDOWN') {
                    badge.className = 'badge badge-warning';
                    badge.textContent = 'STATUS: 【预警】测谎小游戏即将开始 (COUNTDOWN 3秒倒计时中)';
                } else if (data.is_capturing) {
                    badge.className = 'badge badge-online';
                    badge.textContent = 'STATUS: 待机极速监视中 (IDLE - 双轨哨兵已就绪)';
                } else {
                    badge.className = 'badge badge-idle';
                    badge.textContent = 'STATUS: 未选择窗口';
                }

                // 鼠标目标屏幕坐标更新
                const targetElem = document.getElementById('val-mouse-target');
                if (data.mouse_target_screen) {
                    targetElem.textContent = `(${data.mouse_target_screen[0]}, ${data.mouse_target_screen[1]})`;
                } else {
                    targetElem.textContent = '--';
                }

                // 鼠标状态标签更新
                const mousePill = document.getElementById('pill-mouse-status');
                if (!document.getElementById('chk-mouse-control').checked) {
                    mousePill.className = 'status-pill pill-off';
                    mousePill.textContent = '未启用';
                } else if (data.mouse_interrupted) {
                    mousePill.className = 'status-pill pill-interrupted';
                    mousePill.textContent = '已暂停跟随 (松开中断键后再按一次恢复)';
                } else if (data.state === 'ACTIVE' && data.mouse_active) {
                    mousePill.className = 'status-pill pill-active';
                    if (data.mouse_target_screen) {
                        mousePill.textContent = `跟随中 (${data.mouse_target_screen[0]}, ${data.mouse_target_screen[1]})`;
                    } else {
                        mousePill.textContent = '跟随中';
                    }
                } else {
                    mousePill.className = 'status-pill pill-active';
                    mousePill.textContent = '已就绪 (等待小游戏)';
                }
                updateMouseBackendStatus(data.mouse_motion);

                if (data.target_title) {
                    document.getElementById('stream-info-tag').textContent = data.target_title;
                }

                const flElem = document.getElementById('val-false-lock');
                if (flElem) {
                    if (data.false_lock && data.false_lock.active) {
                        flElem.innerHTML = `<span style="color: #ef4444; font-weight: 700;">⚡ 误锁中 (${data.false_lock.remaining_sec.toFixed(1)}s)</span>`;
                    } else {
                        flElem.innerHTML = '<span style="color: #94a3b8;">正常</span>';
                    }
                }

                // 误锁测试卡片徽章更新
                const flBadge = document.getElementById('badge-false-lock');
                if (flBadge) {
                    if (data.false_lock && data.false_lock.active) {
                        flBadge.className = 'badge badge-warning';
                        flBadge.style.color = '#ef4444';
                        flBadge.textContent = `⚡ 误锁中 (${data.false_lock.remaining_sec.toFixed(1)}s)`;
                    } else if (data.state === 'ACTIVE') {
                        flBadge.className = 'badge badge-online';
                        flBadge.style.color = '';
                        flBadge.textContent = '就绪 (可注入误锁)';
                    } else if (data.state === 'COUNTDOWN') {
                        flBadge.className = 'badge badge-warning';
                        flBadge.style.color = '';
                        flBadge.textContent = '就绪 (倒计时)';
                    } else {
                        flBadge.className = 'badge badge-idle';
                        flBadge.style.color = '';
                        flBadge.textContent = '待机 (等待小游戏)';
                    }
                }
            } catch(e) {
                console.error(e);
            }
        }

        async function fetchLogs() {
            try {
                const res = await fetch('/api/logs');
                const sessions = await res.json();
                const container = document.getElementById('session-container');
                if (!sessions || sessions.length === 0) {
                    container.innerHTML = '<div style="color: var(--text-secondary); font-size: 0.85rem; text-align: center; padding: 20px 0;">等待小游戏触发后自动记录...</div>';
                    return;
                }
                container.innerHTML = '';
                sessions.forEach(s => {
                    const div = document.createElement('div');
                    div.className = 'session-item';
                    const isRecording = s.status === 'RECORDING';
                    const tagHtml = isRecording ? 
                        '<span class="tag-recording">● 正在记录</span>' : 
                        '<span class="tag-done">已完成</span>';
                    const roiStr = s.initial_roi ? `[${s.initial_roi.join(',')}]` : '未捕获';
                    
                    div.innerHTML = `
                        <div class="session-item-header">
                            <span style="font-weight: 600; color: #f8fafc;">${s.id}</span>
                            ${tagHtml}
                        </div>
                        <div class="session-item-body">
                            <div>开始: ${s.start_time}</div>
                            <div>游戏ROI: <span style="font-family: monospace; color: var(--accent);">${roiStr}</span></div>
                            <div>记录帧数: <b>${s.total_frames}</b> 帧 (${s.duration_sec.toFixed(2)}s)</div>
                        </div>
                        <div class="session-actions">
                            <a class="btn-primary" href="/api/logs/download?id=${s.id}&format=csv" download="${s.id}.csv">导出 CSV</a>
                            <a class="btn-secondary" href="/api/logs/download?id=${s.id}&format=json" download="${s.id}.json">导出 JSON</a>
                        </div>
                    `;
                    container.appendChild(div);
                });
            } catch(e) {
                console.error(e);
            }
        }

        fetchWindows();
        loadSettings();
        initFalseLockControls();
        fetchLogs();
        setInterval(updateStatus, 300);
        setInterval(fetchLogs, 1500);
    </script>
</body>
</html>
"""

class WebRequestHandler(BaseHTTPRequestHandler):
    def log_message(self, format, *args):
        pass

    def handle(self):
        # A browser may cancel a stream, poll, or download during a refresh.
        # Handle disconnects at the request boundary, including response headers
        # and POST replies; keep other errors visible for diagnosis.
        try:
            super().handle()
        except (ConnectionAbortedError, ConnectionResetError, BrokenPipeError):
            self.close_connection = True

    def do_GET(self):
        parsed = urlparse(self.path)
        qs = parse_qs(parsed.query)

        if parsed.path == '/' or parsed.path == '/index.html':
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Cache-Control', 'no-cache, no-store, must-revalidate')
            self.send_header('Pragma', 'no-cache')
            self.send_header('Expires', '0')
            self.end_headers()
            self.wfile.write(HTML_PAGE.encode('utf-8'))

        elif parsed.path == '/api/windows':
            wins = list_windows()
            res = []
            for w in wins:
                res.append({
                    'hwnd': w.hwnd,
                    'title': w.title,
                    'width': w.rect[2],
                    'height': w.rect[3]
                })
            data = json.dumps(res, ensure_ascii=False).encode('utf-8')
            self.send_response(200)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.end_headers()
            self.wfile.write(data)

        elif parsed.path == '/api/status':
            status = global_engine.get_status()
            data = json.dumps(status, ensure_ascii=False).encode('utf-8')
            self.send_response(200)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.end_headers()
            self.wfile.write(data)

        elif parsed.path == '/api/logs':
            # 返回所有录制的会话列表
            summary = global_engine.logger.get_sessions_summary()
            data = json.dumps(summary, ensure_ascii=False).encode('utf-8')
            self.send_response(200)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.end_headers()
            self.wfile.write(data)

        elif parsed.path == '/api/logs/download':
            session_id = qs.get('id', [''])[0]
            fmt = qs.get('format', ['csv'])[0].lower()
            if not session_id:
                self.send_error(400, 'Missing session id')
                return

            if fmt == 'json':
                sess_data = global_engine.logger.get_session(session_id)
                if not sess_data:
                    self.send_error(404, 'Session not found')
                    return
                out_bytes = json.dumps(sess_data, indent=2, ensure_ascii=False).encode('utf-8')
                self.send_response(200)
                self.send_header('Content-Type', 'application/json; charset=utf-8')
                self.send_header('Content-Disposition', f'attachment; filename="{session_id}.json"')
                self.send_header('Content-Length', str(len(out_bytes)))
                self.end_headers()
                self.wfile.write(out_bytes)
            else:
                csv_text = global_engine.logger.export_csv(session_id)
                if csv_text is None:
                    self.send_error(404, 'Session not found')
                    return
                # Windows 友好带 UTF-8 BOM，Excel 双击直接打开不乱码
                out_bytes = b'\xef\xbb\xbf' + csv_text.encode('utf-8')
                self.send_response(200)
                self.send_header('Content-Type', 'text/csv; charset=utf-8')
                self.send_header('Content-Disposition', f'attachment; filename="{session_id}.csv"')
                self.send_header('Content-Length', str(len(out_bytes)))
                self.end_headers()
                self.wfile.write(out_bytes)

        elif parsed.path == '/api/settings':
            settings = global_engine.get_settings()
            data = json.dumps(settings, ensure_ascii=False).encode('utf-8')
            self.send_response(200)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.end_headers()
            self.wfile.write(data)

        elif parsed.path == '/stream.mjpg':
            global_engine.add_streamer()
            try:
                self.send_response(200)
                self.send_header('Age', '0')
                self.send_header('Cache-Control', 'no-cache, private')
                self.send_header('Pragma', 'no-cache')
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=FRAME')
                self.end_headers()
                last_sent_seq = -1
                while global_engine.running:
                    with global_engine.frame_condition:
                        if global_engine.frame_seq == last_sent_seq:
                            global_engine.frame_condition.wait(timeout=0.05)
                        frame_bytes = global_engine.latest_jpeg
                        cur_seq = global_engine.frame_seq
                    
                    if frame_bytes and cur_seq != last_sent_seq:
                        last_sent_seq = cur_seq
                        self.wfile.write(b'--FRAME\r\n')
                        self.send_header('Content-Type', 'image/jpeg')
                        self.send_header('Content-Length', str(len(frame_bytes)))
                        self.end_headers()
                        self.wfile.write(frame_bytes)
                        self.wfile.write(b'\r\n')
            finally:
                global_engine.remove_streamer()
        else:
            self.send_error(404, 'Not Found')

    def do_POST(self):
        parsed = urlparse(self.path)
        content_length = int(self.headers.get('Content-Length', 0))
        body = self.rfile.read(content_length) if content_length > 0 else b'{}'
        try:
            params = json.loads(body.decode('utf-8')) if body else {}
        except Exception:
            params = {}

        if parsed.path == '/api/bind':
            hwnd = params.get('hwnd')
            title = params.get('title', '')
            global_engine.set_target(hwnd, title)
            self.send_response(200)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.end_headers()
            self.wfile.write(json.dumps({'status': 'ok'}).encode('utf-8'))

        elif parsed.path == '/api/model/select':
            try:
                if not isinstance(params,dict):raise ValueError('请求参数必须是 JSON 对象。')
                if 'path' in params and not isinstance(params['path'],str):raise ValueError('模型路径必须是字符串。')
                global_engine.request_model(params.get('path') if 'path' in params else None)
                response={'status':'queued','model':global_engine.model_selection.snapshot()};code=202
            except (ValueError,RuntimeError) as exc:
                response={'status':'error','error':str(exc)};code=409 if isinstance(exc,RuntimeError) else 400
            self.send_response(code)
            self.send_header('Content-Type','application/json; charset=utf-8')
            self.end_headers()
            self.wfile.write(json.dumps(response,ensure_ascii=False).encode('utf-8'))

        elif parsed.path in ('/api/identity/reload', '/api/identity/select'):
            try:
                if not isinstance(params, dict):
                    raise ValueError('请求参数必须是 JSON 对象。')
                if parsed.path == '/api/identity/select':
                    if 'path' in params and not isinstance(params['path'], str):
                        raise ValueError('权重路径必须是字符串。')
                    request_id = global_engine.request_identity_model(params.get('path'))
                else:
                    request_id = global_engine.request_identity_reload()
                response={'status':'queued','request_id':request_id,'identity_model':global_engine.identity_selection.snapshot()};code=202
            except (ValueError, RuntimeError) as exc:
                response={'status':'error','error':str(exc)};code=409 if isinstance(exc,RuntimeError) else 400
            self.send_response(code)
            self.send_header('Content-Type','application/json; charset=utf-8')
            self.end_headers()
            self.wfile.write(json.dumps(response,ensure_ascii=False).encode('utf-8'))

        elif parsed.path == '/api/settings':
            # 保存新设置
            new_s = global_engine.update_settings(params)
            self.send_response(200)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.end_headers()
            self.wfile.write(json.dumps({'status': 'ok', 'settings': new_s}).encode('utf-8'))

        elif parsed.path in ('/api/false_lock', '/api/test/false_lock'):
            duration = float(params.get('duration', 1.0)) if isinstance(params, dict) else 1.0
            distance = float(params.get('distance', 200.0)) if isinstance(params, dict) else 200.0
            res = global_engine.trigger_false_lock(duration=duration, distance=distance)
            self.send_response(200)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.end_headers()
            self.wfile.write(json.dumps(res, ensure_ascii=False).encode('utf-8'))

        elif parsed.path == '/api/shutdown':
            self.send_response(200)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.end_headers()
            self.wfile.write(json.dumps({'status': 'shutting_down'}).encode('utf-8'))

            def _delayed_exit():
                time.sleep(0.5)
                global_engine.running = False
                # D-067：退出前先把已预约的内置录像结算掉并等后台写盘线程收尾；
                # 否则 os._exit() 会把 daemon 写盘线程连同这一局的 MP4 一起杀掉。
                try:
                    _rec = getattr(global_engine, "ring_recorder", None)
                    if _rec is not None:
                        _rec.force_flush()
                        _rec.close(wait_timeout=3.0)
                except Exception:
                    pass
                os._exit(0)

            threading.Thread(target=_delayed_exit, daemon=True).start()
        else:
            self.send_error(404, 'Not Found')

def main():
    global global_engine
    import argparse
    import atexit
    parser = argparse.ArgumentParser(description="LieDetector Web GUI Monitor")
    parser.add_argument("--port", type=int, default=8088, help="Web server port (default: 8088)")
    parser.add_argument("--host", type=str, default="127.0.0.1", help="Web server host (default: 127.0.0.1)")
    args = parser.parse_args()

    # Bind before attaching a capture target. An occupied port must fail visibly.
    try:
        server = ThreadingHTTPServer((args.host, args.port), WebRequestHandler)
    except OSError as exc:
        parser.exit(1, f"Port {args.port} unavailable; this server did NOT start: {exc}\n")
    global_engine = GlobalWebEngine(target_fps=60.0)
    global_engine.runtime['server_address'] = f'http://{args.host}:{args.port}'
    global_engine.logger.runtime = copy.deepcopy(global_engine.runtime)
    print('Algorithm identity: ' + json.dumps(global_engine.runtime, ensure_ascii=False), flush=True)

    # 记录当前进程 PID，便于安全启停管理
    pid_name = "web_gui.pid" if args.port == 8089 else f"web_gui_{args.port}.pid"
    pid_path = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), pid_name)
    try:
        with open(pid_path, "w", encoding="utf-8") as f:
            f.write(str(os.getpid()))
        def _cleanup_pid():
            if os.path.exists(pid_path):
                try:
                    os.remove(pid_path)
                except Exception:
                    pass
        atexit.register(_cleanup_pid)
    except Exception:
        pass

    wins = list_windows()
    target_cand = None
    for w in wins:
        tl = w.title.lower()
        if 'rtsample' in tl or 'sample' in tl or 'vlc' in tl or 'game' in tl or '游戏' in tl:
            target_cand = (w.hwnd, w.title)
            break
    if target_cand:
        print(f"[*] 自动绑定检测窗口: {target_cand[1]} (HWND={target_cand[0]})")
        global_engine.set_target(target_cand[0], target_cand[1])
    else:
        print("[*] 未检测到默认目标窗口，可在 Web 界面下拉列表中手动选择")

    print("=" * 60)
    print("  图形识别与追踪 Web 控制中心启动成功!")
    print(f"  请在浏览器访问: http://{args.host}:{args.port}")
    print("  按 Ctrl+C 可停止网页服务器")
    print("=" * 60)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n[*] 正在关闭 Web 服务器...")
        global_engine.running = False
        server.server_close()

if __name__ == '__main__':
    main()
