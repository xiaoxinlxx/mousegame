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
    estimate_phase_lag_ms,
    estimate_sinusoid_quadrature,
    load_remote_params_from_settings,
    run_scenario,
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


if __name__ == "__main__":
    unittest.main()
