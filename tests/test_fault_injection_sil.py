"""Pytest SIL Fault-Injection, Parameter-Drift & Fail-Safe Stress Suite."""

from __future__ import annotations

import os
import sys

import pytest

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
SIM_DIR = os.path.join(REPO_ROOT, "sim")
if SIM_DIR not in sys.path:
    sys.path.insert(0, SIM_DIR)

from fault_injection_benchmark import (  # noqa: E402
    FaultProfile,
    build_default_profiles,
    run_failsafe_guard_checks,
    run_fault_scenario,
    run_severe_saturation_failsafe_check,
    run_sonar_fault_sequence,
    run_stability_envelope_sweep,
)


def test_nominal_fusion_baseline_accuracy() -> None:
    res = run_fault_scenario(FaultProfile(name="nom", label="nom"))
    assert res.completed_track is True
    assert res.rmse_mm < 7.5
    assert res.max_abs_err_mm < 15.0
    assert res.false_estops == 0


def test_uart_frame_drop_and_latency_burst_resilience() -> None:
    res = run_fault_scenario(
        FaultProfile(
            name="uart_drop",
            label="uart_drop",
            uart_drop_prob=0.20,
            burst_delay_window=(2.0, 4.5),
            burst_delay_frames=3,
        )
    )
    assert res.completed_track is True
    assert res.dropped_frames >= 10
    assert res.max_abs_err_mm < 35.0
    assert res.false_estops == 0


def test_actuator_saturation_and_deadzone_stability() -> None:
    res = run_fault_scenario(
        FaultProfile(
            name="act_sat",
            label="act_sat",
            steering_sat_radps=1.00,
            steering_deadzone_radps=0.05,
            actuator_alpha=0.22,
        )
    )
    assert res.completed_track is True
    assert res.sat_ratio_pct > 5.0
    assert res.max_abs_err_mm < 35.0


def test_severe_brownout_saturation_triggers_bounded_failsafe_stop() -> None:
    # At R_min=0.26 m and v=0.25 m/s, kinematic yaw demand is ~0.96 rad/s;
    # clipping to 0.65 rad/s must trigger clean line-loss fail-safe stop (v=0), not divergence.
    res = run_severe_saturation_failsafe_check()
    assert res.completed_track is False
    assert res.v_cmd[-1] == 0.0
    assert res.max_abs_err_mm < 60.0


def test_plant_parameter_drift_and_asymmetric_pull() -> None:
    res = run_fault_scenario(
        FaultProfile(
            name="drift",
            label="drift",
            yaw_gain_scale=1.25,
            yaw_bias_radps=0.12,
            speed_gain_scale=0.80,
        )
    )
    assert res.completed_track is True
    assert res.rmse_mm < 15.0
    assert res.max_abs_err_mm < 30.0


def test_vision_blackout_and_adversarial_low_conf_fallback() -> None:
    res = run_fault_scenario(
        FaultProfile(
            name="vis_fail",
            label="vis_fail",
            vision_blackout_window=(1.8, 3.3),
            adversarial_low_conf_window=(3.3, 4.8),
        )
    )
    assert res.completed_track is True
    assert res.fallback_frames >= 50
    assert res.max_abs_err_mm < 25.0


def test_combined_worst_case_fault_survival() -> None:
    profiles = {p.name: p for p in build_default_profiles()}
    res = run_fault_scenario(profiles["combined_worst_case"])
    assert res.completed_track is True
    assert res.false_estops == 0
    assert res.max_abs_err_mm < 35.0


def test_sonar_two_frame_burst_rejection_and_no_echo_fsm() -> None:
    sonar = run_sonar_fault_sequence()
    assert sonar["false_estop_filtered"] == 0
    assert sonar["false_estop_unfiltered"] == 2
    assert sonar["creep_after_nan_samples"] == 3
    assert sonar["stop_after_nan_samples"] == 20
    assert sonar["recovery_frames"] == 1


def test_failsafe_line_loss_timeout_and_red_latch_debounce() -> None:
    guards = run_failsafe_guard_checks()
    assert guards["line_loss_v_at_400ms"] > 0.20
    assert guards["line_loss_v_at_550ms"] == 0.0
    assert guards["latch_after_1_false"] is True
    assert guards["latch_after_2_false"] is True
    assert guards["latch_after_3_false"] is False


def test_2d_latency_gain_stability_envelope() -> None:
    sweep = run_stability_envelope_sweep()
    assert sweep["total_cells"] == 28
    # Nominal 50 ms passes across >=0.85x gain; <0.75x exposes physical v/R_min saturation cliff
    assert all(sweep["pass_grid"][0][2:])
    assert sweep["passed_cells"] >= 20
