# -*- coding: utf-8 -*-
"""tools/bench_visual_servo.py 单元测试：校验相位滞后估计、延迟植物物理不变性与基准可复现性。"""

from __future__ import annotations

import math
import unittest

import numpy as np

from tools.bench_visual_servo import (
    DEFAULT_SCENARIOS,
    DelayedCursorPlant,
    build_scenario,
    cursor_series_to_events,
    estimate_phase_lag_ms,
    estimate_sinusoid_quadrature,
    load_remote_params_from_settings,
    run_scenario,
    summarize_follow_signatures,
)


class PhaseLagEstimatorTests(unittest.TestCase):
    def test_exact_lag_recovery_sinusoid_and_ramp(self):
        dt = 0.001
        t = np.arange(0.0, 4.0, dt)
        true_lag_s = 0.1175  # 117.5 ms（含子采样 0.5 ms）
        omega = 2.0 * math.pi * 0.5
        targets = np.column_stack([600.0 + 150.0 * np.sin(omega * t), np.full_like(t, 384.0)])
        cursors = np.column_stack(
            [600.0 + 150.0 * np.sin(omega * (t - true_lag_s)), np.full_like(t, 384.0)]
        )

        lag_ms, res_rmse = estimate_phase_lag_ms(t, targets, cursors, dt_s=dt)
        self.assertAlmostEqual(lag_ms, 117.5, delta=0.3)
        self.assertLess(res_rmse, 0.2)

        q_lag_ms, amp_ratio = estimate_sinusoid_quadrature(t, targets[:, 0], cursors[:, 0], 0.5)
        self.assertAlmostEqual(q_lag_ms, 117.5, delta=0.3)
        self.assertAlmostEqual(amp_ratio, 1.0, delta=0.005)

    def test_negative_lag_for_leading_cursor(self):
        dt = 0.001
        t = np.arange(0.0, 4.0, dt)
        lead_s = 0.025  # 提前 25 ms -> lag = -25 ms
        omega = 2.0 * math.pi * 0.5
        targets = np.column_stack([600.0 + 120.0 * np.sin(omega * t), np.full_like(t, 384.0)])
        cursors = np.column_stack(
            [600.0 + 120.0 * np.sin(omega * (t + lead_s)), np.full_like(t, 384.0)]
        )
        lag_ms, res_rmse = estimate_phase_lag_ms(t, targets, cursors, dt_s=dt)
        self.assertAlmostEqual(lag_ms, -25.0, delta=0.3)
        self.assertLess(res_rmse, 0.2)


class DelayedPlantTests(unittest.TestCase):
    def test_exact_actuation_and_sensing_delay(self):
        plant = DelayedCursorPlant(
            init_cursor=(500.0, 300.0),
            act_delay_s=0.060,
            sens_delay_s=0.040,
            gain_fn=lambda _t: (2.0, 0.5),
        )
        plant.advance_to(0.0)
        plant.move_rel(10, 20)  # 应于 t=0.060 在屏幕生效 (+20, +10)，并于 t=0.100 被观测

        for step in range(1, 105):
            t = step * 0.001
            plant.advance_to(t)
            if step < 60:
                self.assertEqual(plant.screen_cursor, [500.0, 300.0])
            else:
                self.assertEqual(plant.screen_cursor, [520.0, 310.0])

            ox, oy = plant.observed_cursor_at(t)
            if step < 100:
                self.assertAlmostEqual(ox, 500.0, delta=1e-6)
                self.assertAlmostEqual(oy, 300.0, delta=1e-6)
            else:
                self.assertAlmostEqual(ox, 520.0, delta=1e-6)
                self.assertAlmostEqual(oy, 310.0, delta=1e-6)


class BenchmarkReproducibilityTests(unittest.TestCase):
    def test_deterministic_and_all_scenarios_valid(self):
        params = load_remote_params_from_settings()
        params["human_pursuit_enabled"] = False
        params["arc_max_ratio"] = 0.0

        # 确定性：同配置同种子运行两次必须逐字段相等
        spec = build_scenario("ramp", 0.100)
        r1 = run_scenario(spec, ctrl_kwargs=params, default_latency_s=0.100, seed=1234)
        r2 = run_scenario(spec, ctrl_kwargs=params, default_latency_s=0.100, seed=1234)
        self.assertEqual(r1, r2)
        self.assertLessEqual(r1["phase_lag_ms"], 25.0)
        self.assertLess(r1["rmse_aligned_px"], 5.0)

        # 全场景清单都能正常构建与跑通核心字段
        for name in ("step", "sinusoid", "gain_mismatch"):
            sc = build_scenario(name, 0.100)
            res = run_scenario(sc, ctrl_kwargs=params, default_latency_s=0.100, seed=1234)
            for key in ("rmse_px", "p90_px", "max_px", "phase_lag_ms", "rmse_aligned_px"):
                self.assertIsNotNone(res[key], f"{name} 缺少指标 {key}")
        self.assertIn("latency_mismatch", DEFAULT_SCENARIOS)


class VisualServoAcceptanceTests(unittest.TestCase):
    """锁定 D-063 延迟补偿、分轴 RLS 增益自适应与有界在线延迟估计的验收红线。"""

    def _pure_params(self) -> dict:
        params = load_remote_params_from_settings()
        params["hardware_latency_s"] = 0.100
        params["settle_delay_s"] = 0.100
        params["human_pursuit_enabled"] = False
        params["arc_max_ratio"] = 0.0
        return params

    def test_delay_compensation_acceptance_criteria(self):
        params = self._pure_params()

        r_ramp = run_scenario(build_scenario("ramp", 0.100), ctrl_kwargs=params, default_latency_s=0.100)
        self.assertLessEqual(r_ramp["phase_lag_ms"], 25.0)
        self.assertLessEqual(r_ramp["rmse_px"], 8.0)

        r_sin = run_scenario(build_scenario("sinusoid", 0.100), ctrl_kwargs=params, default_latency_s=0.100)
        self.assertLessEqual(r_sin["phase_lag_ms"], 50.0)
        self.assertLessEqual(r_sin["rmse_px"], 22.0)
        self.assertLessEqual(r_sin["p90_px"], 32.0)

        r_cir = run_scenario(build_scenario("circle", 0.100), ctrl_kwargs=params, default_latency_s=0.100)
        self.assertLessEqual(r_cir["phase_lag_ms"], 50.0)
        self.assertLessEqual(r_cir["rmse_px"], 22.0)
        self.assertLessEqual(r_cir["p90_px"], 32.0)

        r_rnd = run_scenario(build_scenario("random", 0.100), ctrl_kwargs=params, default_latency_s=0.100)
        self.assertLessEqual(r_rnd["phase_lag_ms"], 65.0)
        self.assertLessEqual(r_rnd["rmse_px"], 28.0)
        self.assertLessEqual(r_rnd["p90_px"], 45.0)

        r_step = run_scenario(build_scenario("step", 0.100), ctrl_kwargs=params, default_latency_s=0.100)
        self.assertLessEqual(r_step["step_metrics"]["overshoot_pct"], 8.0)

    def test_gain_adaptation_low_gain_and_step_jump(self):
        params = self._pure_params()
        r_gm = run_scenario(build_scenario("gain_mismatch", 0.100), ctrl_kwargs=params, default_latency_s=0.100)
        p1 = r_gm["gain_metrics"]["phase1_0_4s"]
        p2 = r_gm["gain_metrics"]["phase2_4_8s"]
        for phase_name, ph in (("phase1", p1), ("phase2", p2)):
            for ax_i, t_conv in enumerate(ph["converge_10pct_s"]):
                self.assertIsNotNone(t_conv, f"{phase_name} axis {ax_i} 未进入 ±10%")
                self.assertLessEqual(t_conv, 1.0, f"{phase_name} axis {ax_i} 收敛超时: {t_conv}s")
        self.assertLessEqual(r_gm["smith_drift_p95_px"], 6.0)

    def test_online_latency_adaptation_bounded_and_robust(self):
        params = self._pure_params()
        r_lm = run_scenario(build_scenario("latency_mismatch", 0.100), ctrl_kwargs=params, default_latency_s=0.100)
        self.assertGreaterEqual(r_lm["final_est_latency_ms"], 115.0)
        self.assertLessEqual(r_lm["final_est_latency_ms"], 160.0)
        self.assertLessEqual(abs(r_lm["circle_metrics"]["radial_bias_px"]), 8.0)
        self.assertLessEqual(r_lm["smith_drift_p95_px"], 3.5)
        self.assertEqual(r_lm["reversal_rate_pct"], 0.0)

        # 匀速斜坡无变向激励时不得误估偏移
        r_ramp = run_scenario(build_scenario("ramp", 0.100), ctrl_kwargs=params, default_latency_s=0.100)
        self.assertGreaterEqual(r_ramp["final_est_latency_ms"], 90.0)
        self.assertLessEqual(r_ramp["final_est_latency_ms"], 110.0)

    def test_uvc_frame_jitter_immunity_and_noisy_target_smoothness(self):
        """D-065 回归锁：实机 ±14ms UVC 帧到达抖动不得引发增益抽风，且 YOLO 框抖动时自动抑制微抖与反向折返。"""
        import random
        from tools.remote_override import RemoteOverrideController

        params = self._pure_params()
        rng = random.Random(2026)
        t_now = [0.0]

        def clock():
            return t_now[0]

        def sleeper(dt):
            t_now[0] += float(dt)

        init_cur = (683.0, 384.0)
        plant = DelayedCursorPlant(
            init_cursor=init_cur,
            act_delay_s=0.060,
            sens_delay_s=0.040,
            gain_fn=lambda _t: (1.0, 1.0),
        )

        class _Client:
            def start(self, **_kw):
                pass

            def end(self, **_kw):
                pass

            def move_rel(self, dx, dy):
                plant.move_rel(int(dx), int(dy))

            def mouse_button(self, *_a, **_kw):
                pass

        class _FP:
            def __init__(self):
                self._fid = 0
                self._frame = np.zeros((768, 1366, 3), dtype=np.uint8)

            def push(self):
                self._fid += 1

            def wait_new_frame(self, last_fid, timeout=0.02):
                if self._fid > last_fid:
                    return self._frame, False, self._fid
                return None, False, last_fid

        class _Loc:
            def __init__(self, x, y):
                self.x = x
                self.y = y
                self.score = 0.95
                self.method = "template-roi"
                self.candidates = 1
                self.ok = True

        fp = _FP()
        kw = dict(params)
        kw["rng"] = random.Random(77)
        kw["clock"] = clock
        kw["sleeper"] = sleeper
        ctrl = RemoteOverrideController(_Client(), fp, template=None, **kw)

        def noisy_locate(frame=None, hint=None, allow_probe=True):
            # 模拟实机 60fps UVC ±14ms 帧到达时间戳抖动 + 0.8px 模板噪声
            j = rng.uniform(-0.014, 0.014)
            ox, oy = plant.observed_cursor_at(max(0.0, t_now[0] + j))
            return _Loc(ox + rng.gauss(0.0, 0.8), oy + rng.gauss(0.0, 0.8))

        ctrl.locate_cursor = noisy_locate
        ctrl._active = True
        ctrl.cursor = init_cur
        ctrl._reset_dual_loop_state(init_cur)

        dt_m = 0.010
        next_m = dt_m
        next_v = 0.030
        next_t = 0.0
        gxs: list[float] = []
        gys: list[float] = []
        cur_pts: list[tuple[float, float]] = []
        t_end = 8.0
        t_cur = 0.0
        while t_cur <= t_end:
            t_cur = min(next_m, next_v, next_t)
            if t_cur > t_end:
                break
            t_now[0] = t_cur
            plant.advance_to(t_cur)
            if next_t <= t_cur + 1e-9:
                # 36 Hz 带 2.2px YOLO 框抖动的曲线目标
                true_x = 683.0 + 130.0 * math.sin(2.0 * math.pi * 0.35 * t_cur)
                true_y = 384.0 + 95.0 * math.cos(2.0 * math.pi * 0.27 * t_cur)
                ctrl.submit_target(
                    true_x + rng.gauss(0.0, 2.2),
                    true_y + rng.gauss(0.0, 2.2),
                    confidence=0.82,
                )
                if t_cur >= 1.5:
                    cur_pts.append((plant.screen_cursor[0], plant.screen_cursor[1]))
                    gxs.append(ctrl._gain_x)
                    gys.append(ctrl._gain_y)
                next_t = t_cur + (1.0 / 36.0)
            if next_v <= t_cur + 1e-9:
                fp.push()
                ctrl._vision_step()
                next_v = t_cur + rng.uniform(0.025, 0.038)
            if next_m <= t_cur + 1e-9:
                ctrl._motion_step(dt_m)
                next_m = t_cur + dt_m

        # 1) UVC ±14ms 抖动下增益严禁抽风（旧版 D-063 抽风至 [0.56, 1.52]、单跳 0.5+）
        self.assertGreaterEqual(min(gxs), 0.88, f"gain_x 过低: {min(gxs):.3f}")
        self.assertLessEqual(max(gxs), 1.12, f"gain_x 过高: {max(gxs):.3f}")
        self.assertGreaterEqual(min(gys), 0.88, f"gain_y 过低: {min(gys):.3f}")
        self.assertLessEqual(max(gys), 1.12, f"gain_y 过高: {max(gys):.3f}")
        max_dg = max(
            max(abs(gxs[i] - gxs[i - 1]) for i in range(1, len(gxs))),
            max(abs(gys[i] - gys[i - 1]) for i in range(1, len(gys))),
        )
        self.assertLessEqual(max_dg, 0.08, f"单帧增益跳变过大: {max_dg:.3f}")

        # 2) 在线噪声估计准确识别实机框抖动并显著压低光标反向折返率
        self.assertGreaterEqual(ctrl._target_noise_px, 1.2)
        revs = 0
        mov = 0
        for i in range(1, len(cur_pts) - 1):
            v0x, v0y = cur_pts[i][0] - cur_pts[i - 1][0], cur_pts[i][1] - cur_pts[i - 1][1]
            v1x, v1y = cur_pts[i + 1][0] - cur_pts[i][0], cur_pts[i + 1][1] - cur_pts[i][1]
            n0, n1 = math.hypot(v0x, v0y), math.hypot(v1x, v1y)
            if n0 > 1.0 and n1 > 1.0:
                mov += 1
                if (v0x * v1x + v0y * v1y) / (n0 * n1) < 0.0:
                    revs += 1
        rev_pct = (100.0 * revs / mov) if mov else 0.0
        self.assertLessEqual(rev_pct, 5.0, f"噪声目标下光标反向折返率过高: {rev_pct:.1f}%")

    def test_follow_signature_and_human_vs_pure_comparison(self):
        """D-066：bench_visual_servo 接入 human_profile 连续跟随签名，拟人模式保持高 <=30px 命中与低反转率。"""
        import json
        import tempfile
        from pathlib import Path

        # 1) 配置加载兼容新 remote_human_* 字段及旧 mouse_pause_* 回退
        loaded = load_remote_params_from_settings()
        for key in (
            "human_pause_enabled",
            "human_pause_rate_hz",
            "human_pause_ms",
            "human_pause_max_err_px",
            "human_startup_ramp_s",
            "human_overshoot_px",
            "human_tremor_ratio",
        ):
            self.assertIn(key, loaded, f"web_settings.json 映射缺少 {key}")

        with tempfile.TemporaryDirectory() as td:
            legacy_cfg = Path(td) / "legacy.json"
            legacy_cfg.write_text(
                json.dumps({"mouse_pause_enabled": True, "mouse_pause_rate_hz": 0.5, "mouse_pause_ms": 62.0}),
                encoding="utf-8",
            )
            fb = load_remote_params_from_settings(legacy_cfg)
            self.assertTrue(fb["human_pause_enabled"])
            self.assertEqual(fb["human_pause_rate_hz"], 0.5)
            self.assertEqual(fb["human_pause_ms"], 62.0)

        # 2) 同条件对比纯伺服 (--no-human) 与默认拟人模式
        pure_kw = self._pure_params()
        human_kw = load_remote_params_from_settings()
        human_kw["hardware_latency_s"] = 0.100
        human_kw["settle_delay_s"] = 0.100
        human_kw["human_pursuit_enabled"] = True

        pure_res = []
        human_res = []
        for sc_name in ("ramp", "sinusoid", "circle", "random"):
            sc = build_scenario(sc_name, 0.100)
            rp = run_scenario(sc, ctrl_kwargs=pure_kw, default_latency_s=0.100, seed=2026)
            rh = run_scenario(sc, ctrl_kwargs=human_kw, default_latency_s=0.100, seed=2026)
            pure_res.append(rp)
            human_res.append(rh)

            # 两个模式都产出完整的 follow_signature 与 <=30px 命中率
            for res in (rp, rh):
                self.assertIn("le30_pct", res)
                sig = res.get("follow_signature") or {}
                for sk in ("rate_hz", "gap_ms", "step_px", "micro_pause", "scale_40ms", "jitter_px"):
                    self.assertIn(sk, sig, f"{sc_name} 缺少签名字段 {sk}")

        # 拟人模式在动态场景保持高命中率且不抬高稳态方向反转率
        h_sum = summarize_follow_signatures(human_res)
        p_sum = summarize_follow_signatures(pure_res)
        self.assertGreaterEqual(h_sum["le30_pct_mean"], 94.0, f"拟人动态场景 <=30px 偏低: {h_sum}")
        self.assertLessEqual(h_sum["rev_rate_pct_mean"], 1.5, f"拟人动态场景反转率偏高: {h_sum}")
        # 发包间隔分布 p90 应脱离纯伺服的固定 10.0ms 等间隔节律
        self.assertGreater(h_sum["gap_p90_ms_mean"], p_sum["gap_p90_ms_mean"])

        # 3) 事件抽样辅助函数在光标静止时不产生虚假事件
        ts = np.arange(0.0, 0.1, 0.001)
        pts = np.zeros((len(ts), 2), dtype=np.float64)
        pts[50:, 0] = 3.0
        evs = cursor_series_to_events(ts, pts)
        self.assertEqual(len(evs), 2)


if __name__ == "__main__":
    unittest.main()
