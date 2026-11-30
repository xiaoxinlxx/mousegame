"""HUD rendering shared by the web preview."""
from __future__ import annotations
import time
import cv2
import numpy as np
from tracker.state_machine import DetectorState, StateMachineResult

def draw_hud(
    frame: np.ndarray,
    sm_res: StateMachineResult,
    window_title: str,
    fps: float,
    scale_display: float = 1.0,
    capture_mode: str = "",
    false_lock_info: dict | None = None,
) -> np.ndarray:
    """Renders user-facing HUD overlay on top of the live captured frame."""
    overlay = frame.copy()
    h, w = overlay.shape[:2]
    mode_str = f" [{capture_mode}]" if capture_mode else ""

    # 1. Active State Rendering
    if sm_res.state == DetectorState.ACTIVE and sm_res.track_result is not None:
        tr = sm_res.track_result

        # Blue Bounding Box for the mini-game dialog arena (BGR format: 255, 140, 0 is bright sky blue)
        if tr.dialog_roi is not None:
            bx, by, bw, bh = tr.dialog_roi
            cv2.rectangle(overlay, (bx, by), (bx + bw, by + bh), (255, 140, 0), 2)
            cv2.putText(
                overlay,
                f"Mini-game Arena: [{bx},{by} {bw}x{bh}]",
                (bx + 8, max(24, by - 8)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (255, 140, 0),
                2,
            )

        if tr.initialized:
            rx, ry = int(round(tr.x)), int(round(tr.y))

            is_fl = false_lock_info and false_lock_info.get("active", False)
            if is_fl:
                fl_pos = false_lock_info.get("pos", (rx, ry))
                fx, fy = int(round(fl_pos[0])), int(round(fl_pos[1]))
                rem_s = float(false_lock_info.get("remaining_sec", 1.0))
                t_p = int((time.time() * 10) % 2)
                c_warn = (0, 0, 255) if t_p else (0, 215, 255)

                # Eye-catching pulsing reticle
                r_pulse = 38 + (7 if t_p else 0)
                cv2.circle(overlay, (fx, fy), r_pulse, c_warn, 3)
                cv2.circle(overlay, (fx, fy), 20, (0, 255, 255), 2)
                cv2.circle(overlay, (fx, fy), 6, c_warn, -1)
                cv2.line(overlay, (fx - 34, fy), (fx + 34, fy), c_warn, 2)
                cv2.line(overlay, (fx, fy - 34), (fx, fy + 34), c_warn, 2)

                # 4-Corner targeting brackets [ ]
                b_hw = 36
                b_len = 16
                # top-left
                cv2.line(overlay, (fx - b_hw, fy - b_hw), (fx - b_hw + b_len, fy - b_hw), (0, 255, 255), 3)
                cv2.line(overlay, (fx - b_hw, fy - b_hw), (fx - b_hw, fy - b_hw + b_len), (0, 255, 255), 3)
                # top-right
                cv2.line(overlay, (fx + b_hw, fy - b_hw), (fx + b_hw - b_len, fy - b_hw), (0, 255, 255), 3)
                cv2.line(overlay, (fx + b_hw, fy - b_hw), (fx + b_hw, fy - b_hw + b_len), (0, 255, 255), 3)
                # bottom-left
                cv2.line(overlay, (fx - b_hw, fy + b_hw), (fx - b_hw + b_len, fy + b_hw), (0, 255, 255), 3)
                cv2.line(overlay, (fx - b_hw, fy + b_hw), (fx - b_hw, fy + b_hw - b_len), (0, 255, 255), 3)
                # bottom-right
                cv2.line(overlay, (fx + b_hw, fy + b_hw), (fx + b_hw - b_len, fy + b_hw), (0, 255, 255), 3)
                cv2.line(overlay, (fx + b_hw, fy + b_hw), (fx + b_hw, fy + b_hw - b_len), (0, 255, 255), 3)

                dur_s = float(false_lock_info.get("duration_sec", 1.0))
                dist_px = float(false_lock_info.get("distance_px", 0.0))

                # Floating warning badge
                lbl_text = f"[!] FALSE LOCK (rem: {rem_s:.2f}s, d: {dist_px:.0f}px)"
                (tw, th), _ = cv2.getTextSize(lbl_text, cv2.FONT_HERSHEY_SIMPLEX, 0.65, 2)
                cv2.rectangle(overlay, (fx + 44, fy - 20), (fx + 56 + tw, fy + th + 6), (0, 0, 160), -1)
                cv2.rectangle(overlay, (fx + 44, fy - 20), (fx + 56 + tw, fy + th + 6), (0, 255, 255), 2)
                cv2.putText(overlay, lbl_text, (fx + 50, fy + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 2)

                # Top Status Bar (Bold Crimson Alert)
                header_bg = overlay[:54, :]
                cv2.addWeighted(np.full_like(header_bg, (0, 0, 160)), 0.78, header_bg, 0.22, 0, header_bg)
                status_text = (
                    f"[PERTURBATION TEST] False Lock (t={dur_s:.1f}s, l={dist_px:.0f}px) Active! Remaining: {rem_s:.2f}s | "
                    f"Pos: ({fx}, {fy}) | FPS: {fps:4.1f}"
                )
                cv2.putText(overlay, status_text, (20, 36), cv2.FONT_HERSHEY_SIMPLEX, 0.72, (0, 255, 255), 2)

            else:
                # Orange diff peak (raw inter-frame motion center for comparison)
                if tr.diff_x > 0 and tr.diff_y > 0:
                    dx_p, dy_p = int(round(tr.diff_x)), int(round(tr.diff_y))
                    cv2.circle(overlay, (dx_p, dy_p), 18, (0, 140, 255), 1)
                    cv2.line(overlay, (dx_p - 10, dy_p), (dx_p + 10, dy_p), (0, 140, 255), 1)
                    cv2.line(overlay, (dx_p, dy_p - 10), (dx_p, dy_p + 10), (0, 140, 255), 1)

                # Red Target Crosshair & Circle (Predicted True Shape Center via Human Hand Filter)
                cv2.circle(overlay, (rx, ry), 28, (0, 0, 255), 2)
                cv2.circle(overlay, (rx, ry), 4, (0, 0, 255), -1)
                cv2.line(overlay, (rx - 16, ry), (rx + 16, ry), (0, 0, 255), 2)
                cv2.line(overlay, (rx, ry - 16), (rx, ry + 16), (0, 0, 255), 2)
                cv2.putText(
                    overlay,
                    f"True Center: ({rx}, {ry})",
                    (rx + 32, ry + 8),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.55,
                    (0, 0, 255),
                    2,
                )

                # Top Status Bar
                header_bg = overlay[:54, :]
                if false_lock_info and false_lock_info.get("phase") == "RECOVERING":
                    dur_s = float(false_lock_info.get("duration_sec", 1.0))
                    dist_px = float(false_lock_info.get("distance_px", 0.0))
                    cv2.addWeighted(np.full_like(header_bg, (100, 50, 0)), 0.75, header_bg, 0.25, 0, header_bg)
                    status_text = (
                        f"[RECOVERY] False lock ({dur_s:.1f}s, {dist_px:.0f}px) released! Re-acquiring true target... | "
                        f"Center: ({rx}, {ry}) | FPS: {fps:4.1f}"
                    )
                    cv2.putText(overlay, status_text, (20, 36), cv2.FONT_HERSHEY_SIMPLEX, 0.72, (0, 255, 200), 2)
                else:
                    cv2.addWeighted(np.zeros_like(header_bg), 0.6, header_bg, 0.4, 0, header_bg)
                    status_text = (
                        f"[TRACKING ACTIVE{mode_str}] Target: {sm_res.target_shape} | "
                        f"Center: ({rx}, {ry}) | "
                        f"FPS: {fps:4.1f} | Frames: {sm_res.session_frames}"
                    )
                    cv2.putText(overlay, status_text, (20, 36), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (0, 255, 0), 2)

    # 2. Pre-announcement COUNTDOWN State Rendering
    elif sm_res.state == DetectorState.COUNTDOWN:
        # Amber/Gold box for dialog
        if sm_res.dialog_bbox is not None:
            dx, dy, dw, dh = sm_res.dialog_bbox
            cv2.rectangle(overlay, (dx, dy), (dx + dw, dy + dh), (0, 215, 255), 2)
            cv2.putText(
                overlay,
                "[PRE-ALERT] Modal Dialog Locked",
                (dx + 8, max(24, dy - 8)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (0, 215, 255),
                2,
            )

        if sm_res.dialog_center is not None:
            cx, cy = sm_res.dialog_center
            # Amber target indicator at center of upcoming arena
            cv2.circle(overlay, (cx, cy), 22, (0, 215, 255), 2)
            cv2.circle(overlay, (cx, cy), 4, (0, 215, 255), -1)
            cv2.putText(
                overlay,
                "Ready Center",
                (cx + 26, cy + 6),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (0, 215, 255),
                2,
            )

        # Header warning banner
        header_bg = overlay[:52, :]
        cv2.addWeighted(np.zeros_like(header_bg), 0.7, header_bg, 0.3, 0, header_bg)
        status_text = (
            f"[PRE-ALERT{mode_str}] Lie Detector Dialog Detected! Mini-game starting in ~3s... | "
            f"FPS: {fps:4.1f}"
        )
        pulse = int((time.time() * 5) % 2)
        dot_color = (0, 215, 255) if pulse else (0, 140, 200)
        cv2.circle(overlay, (15, 26), 7, dot_color, -1)
        cv2.putText(overlay, status_text, (30, 35), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 215, 255), 2)

    # 3. Standby / IDLE State Rendering
    else:
        # Dark translucent banner at the top
        header_bg = overlay[:52, :]
        cv2.addWeighted(np.zeros_like(header_bg), 0.6, header_bg, 0.4, 0, header_bg)
        status_text = (
            f"[STANDBY{mode_str}] Monitoring: {window_title[:26]} | "
            f"Waiting for mini-game spawn... | FPS: {fps:4.1f} (Press Q to quit)"
        )
        pulse = int((time.time() * 3) % 2)
        dot_color = (0, 255, 0) if pulse else (0, 160, 0)
        cv2.circle(overlay, (15, 26), 6, dot_color, -1)
        cv2.putText(overlay, status_text, (30, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (220, 220, 220), 2)


    if scale_display != 1.0 and scale_display > 0.1:
        new_w = int(w * scale_display)
        new_h = int(h * scale_display)
        overlay = cv2.resize(overlay, (new_w, new_h), interpolation=cv2.INTER_AREA)

    return overlay

def draw_minimized_placeholder(window_title: str) -> np.ndarray:
    """Generates a clean responsive placeholder screen when target window is minimized."""
    placeholder = np.zeros((480, 850, 3), dtype=np.uint8)
    # Add subtle border
    cv2.rectangle(placeholder, (10, 10), (840, 470), (60, 60, 60), 1)
    cv2.putText(
        placeholder,
        "[ Target Window Minimized - Monitoring Paused ]",
        (130, 210),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.8,
        (0, 180, 255),
        2,
    )
    cv2.putText(
        placeholder,
        f"Window: {window_title[:45]}",
        (160, 260),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.65,
        (200, 200, 200),
        1,
    )
    cv2.putText(
        placeholder,
        "Restore or un-minimize the window to automatically resume tracking (Press Q to quit)",
        (85, 310),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.5,
        (140, 140, 140),
        1,
    )
    return placeholder
