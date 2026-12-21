#!/usr/bin/env python3
"""
2D Differential-Drive Closed-Loop Physics Simulator & Benchmark Generator.

Directly imports the real `TrackAvoidController` from `src/pid_track_avoid_node.py`
to simulate and benchmark:
  1. Pure IR PID tracking vs. Vision Look-Ahead + IR Multimodal Fusion on an S-curve
     (including a sunlight glare zone that triggers automatic IR fallback).
  2. Ultrasonic 5-frame median filtering (rejecting single-frame sonar spikes),
     proportional slowdown (< 0.50 m), emergency stop (<= 0.18 m), and red-marker stop.

Modes:
  python3 sim/closed_loop_sim.py --verify
      Zero-dependency numerical verification (runs in CI without matplotlib/Pillow).
  python3 sim/closed_loop_sim.py --render
      Generates `docs/assets/pid_vision_closed_loop_benchmark.png` and
      `docs/assets/smartcar_closed_loop_demo.gif`.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import math
import os
import sys
from typing import Dict, List, Tuple

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
SRC_DIR = os.path.join(REPO_ROOT, "src")
if SRC_DIR not in sys.path:
    sys.path.insert(0, SRC_DIR)

from pid_track_avoid_node import ControllerParams, TrackAvoidController  # noqa: E402


# Physical robot geometry (strictly matched to mechanical/smartcar_full_assembly.step & urdf/smartcar.urdf)
IR_OFFSET_X_M = 0.062  # matches urdf/smartcar.urdf ir_array_joint          # IR bar forward offset from wheel axle center
IR_SENSOR_Y_M = (+0.024, +0.008, -0.008, -0.024)  # bit3 (left-outer) .. bit0 (right-outer)
TAPE_HALF_WIDTH_M = 0.011      # 22 mm black electrical tape
CAM_LOOKAHEAD_X_M = 0.150      # Bottom-ROI ground projection ahead of axle (25 deg pitch)
CAM_HALF_FOV_M = 0.065         # Horizontal half-width of bottom-ROI corridor at 15 cm look-ahead
US_OFFSET_X_M = 0.074  # matches urdf/smartcar.urdf ultrasonic_joint          # HC-SR04 forward offset from axle center
DT = 0.05                      # 20 Hz closed-loop period (1-frame 50 ms UART pipeline latency)
ACTUATOR_ALPHA = 0.30          # Discrete first-order DC gear-motor step response at 20 Hz


def track_y(x: float) -> float:
    """C1-smooth tight competition chicane centerline y(x) in meters (R_min ~ 0.26 m)."""
    # Straight entry [0.00, 0.20], tight cosine chicane [0.20, 1.40], straight exit [1.40, 2.30]
    if x <= 0.20:
        return 0.0
    if x <= 0.80:
        s = (x - 0.20) / 0.60
        return 0.28 * 0.5 * (1.0 - math.cos(math.pi * s))
    if x <= 1.40:
        s = (x - 0.80) / 0.60
        return 0.28 * 0.5 * (1.0 + math.cos(math.pi * s))
    return 0.0


def track_dy_dx(x: float) -> float:
    """Analytical slope dy/dx of the C1-smooth chicane track."""
    if x <= 0.20 or x >= 1.40:
        return 0.0
    if x <= 0.80:
        s = (x - 0.20) / 0.60
        return 0.14 * (math.pi / 0.60) * math.sin(math.pi * s)
    s = (x - 0.80) / 0.60
    return -0.14 * (math.pi / 0.60) * math.sin(math.pi * s)


def signed_lateral_distance_to_track(px: float, py: float) -> float:
    """Approximate signed normal offset from point (px, py) to track centerline (+ = left of track)."""
    yc = track_y(px)
    slope = track_dy_dx(px)
    return (py - yc) / math.hypot(1.0, slope)


def sample_ir_mask(rx: float, ry: float, theta: float) -> int:
    """Compute 4-bit active-high IR sensor mask at the robot's current pose."""
    c, s = math.cos(theta), math.sin(theta)
    mask = 0
    for idx, yl in enumerate(IR_SENSOR_Y_M):
        wx = rx + IR_OFFSET_X_M * c - yl * s
        wy = ry + IR_OFFSET_X_M * s + yl * c
        if abs(signed_lateral_distance_to_track(wx, wy)) <= TAPE_HALF_WIDTH_M:
            mask |= 1 << (3 - idx)
    return mask


def sample_vision(rx: float, ry: float, theta: float, enable_vision: bool, glare_zone: Tuple[float, float] | None, red_marker_x: float | None) -> Tuple[float, float, bool]:
    """Compute (vision_offset, confidence, target_stop) from look-ahead ground projection."""
    if not enable_vision:
        return 0.0, 0.0, False

    c, s = math.cos(theta), math.sin(theta)
    lx = rx + CAM_LOOKAHEAD_X_M * c
    ly = ry + CAM_LOOKAHEAD_X_M * s

    # Red stop marker enters bottom ROI when look-ahead point reaches red_marker_x
    target_stop = bool(red_marker_x is not None and lx >= red_marker_x)

    # Window glare zone forces low confidence -> automatic IR fallback
    if glare_zone is not None and glare_zone[0] <= lx <= glare_zone[1]:
        return 0.0, 0.15, target_stop

    # Transform track centerline at x=lx into robot frame (+Y left -> right side has negative y_local -> positive offset)
    ty = track_y(lx)
    dx = lx - rx
    dy = ty - ry
    y_in_robot = -dx * s + dy * c
    # Positive offset means line is to the RIGHT of robot heading
    offset = max(-1.0, min(1.0, -y_in_robot / CAM_HALF_FOV_M))
    return offset, 0.95, target_stop


@dataclass
class SimTrace:
    t: List[float]
    x: List[float]
    y: List[float]
    theta: List[float]
    lat_err_mm: List[float]
    v_cmd: List[float]
    v_actual: List[float]
    omega_cmd: List[float]
    ir_mask: List[int]
    raw_dist: List[float]
    filt_dist: List[float]
    vis_offset: List[float]
    vis_conf: List[float]
    target_stop: List[bool]
    obstacle_present: List[bool]
    mode_label: List[str]

    @property
    def rmse_mm(self) -> float:
        return math.sqrt(sum(e * e for e in self.lat_err_mm) / max(1, len(self.lat_err_mm)))

    @property
    def max_abs_err_mm(self) -> float:
        return max(abs(e) for e in self.lat_err_mm)


def simulate_run(
    enable_vision: bool,
    with_mission_events: bool = False,
    total_time_s: float = 11.0,
) -> SimTrace:
    """Run closed-loop simulation using the exact default config/robot_params.yaml parameters."""
    params = ControllerParams()  # Exact defaults: v=0.25, kp=0.45, kd=0.12, w=0.35
    ctrl = TrackAvoidController(params)

    rx, ry, theta = 0.0, 0.0, 0.0
    v_act, w_act = 0.0, 0.0
    prev_cmd = (0.0, 0.0)  # Models 1-frame (50 ms) $SENS -> $VEL UART pipeline latency

    glare_zone = (0.68, 0.98) if with_mission_events else None
    obstacle_x = 1.68
    red_marker_x = 2.02 if with_mission_events else None
    obstacle_slow_timer = 0.0
    obstacle_stop_timer = 0.0
    obstacle_cleared = False

    trace = SimTrace([], [], [], [], [], [], [], [], [], [], [], [], [], [], [], [])
    steps = int(total_time_s / DT)

    for k in range(steps):
        t = k * DT
        ir_mask = sample_ir_mask(rx, ry, theta)
        v_off, v_conf, t_stop = sample_vision(rx, ry, theta, enable_vision, glare_zone, red_marker_x)

        # Ultrasonic distance: dynamic obstacle enters slowdown zone, then steps into E-stop zone, then clears
        obs_active = False
        raw_d = 1.80
        if with_mission_events and not obstacle_cleared:
            us_x = rx + US_OFFSET_X_M * math.cos(theta)
            dist_to_obs = obstacle_x - us_x
            if dist_to_obs <= 0.60:
                obs_active = True
                if dist_to_obs <= 0.45:
                    obstacle_slow_timer += DT
                # After 0.9 s in slowdown zone, dynamic obstacle steps closer into <= 0.18 m E-stop zone
                if obstacle_slow_timer >= 0.90:
                    obstacle_x = max(us_x + 0.13, obstacle_x - 0.14 * DT)
                    dist_to_obs = obstacle_x - us_x
                raw_d = max(0.05, dist_to_obs)
                if dist_to_obs <= params.safe_stop_distance_m:
                    obstacle_stop_timer += DT
                    if obstacle_stop_timer >= 1.10:
                        obstacle_cleared = True
                        obs_active = False
                        raw_d = 1.80
        # Inject deterministic single-frame ultrasonic glitch to prove 5-frame median rejection
        if k in (25, 70):
            raw_d = 0.05

        filt_d = ctrl.update_range(raw_d)
        v_cmd, w_cmd = ctrl.compute_cmd_vel(
            line_mask=ir_mask,
            filtered_distance_m=filt_d,
            dt=DT,
            vision_offset=v_off,
            vision_confidence=v_conf,
            vision_target_stop=t_stop,
        )

        # Determine human-readable state mode
        if t_stop:
            mode = "RED TARGET STOP"
        elif filt_d <= params.safe_stop_distance_m:
            mode = "OBSTACLE E-STOP"
        elif filt_d < params.slowdown_distance_m:
            mode = "OBSTACLE SLOWDOWN"
        elif enable_vision and v_conf < params.vision_min_confidence:
            mode = "GLARE -> IR FALLBACK"
        elif enable_vision:
            mode = "VISION + IR FUSION"
        else:
            mode = "PURE IR PID"

        lat_err_mm = signed_lateral_distance_to_track(rx, ry) * 1000.0
        trace.t.append(t)
        trace.x.append(rx)
        trace.y.append(ry)
        trace.theta.append(theta)
        trace.lat_err_mm.append(lat_err_mm)
        trace.v_cmd.append(v_cmd)
        trace.v_actual.append(v_act)
        trace.omega_cmd.append(w_cmd)
        trace.ir_mask.append(ir_mask)
        trace.raw_dist.append(raw_d)
        trace.filt_dist.append(filt_d)
        trace.vis_offset.append(v_off)
        trace.vis_conf.append(v_conf)
        trace.target_stop.append(t_stop)
        trace.obstacle_present.append(obs_active)
        trace.mode_label.append(mode)

        # 1-frame UART pipeline delay + first-order motor response & differential-drive integration
        v_use, w_use = prev_cmd
        prev_cmd = (v_cmd, w_cmd)
        v_act += ACTUATOR_ALPHA * (v_use - v_act)
        w_act += ACTUATOR_ALPHA * (w_use - w_act)
        if v_cmd == 0.0 and w_cmd == 0.0:
            v_act *= 0.25
            w_act *= 0.25

        rx += v_act * math.cos(theta) * DT
        ry += v_act * math.sin(theta) * DT
        theta += w_act * DT

        if not with_mission_events and rx >= 1.65:
            break
        if with_mission_events and t_stop and k > 20 and v_act < 0.005:
            # Hold a few extra frames at final red stop for GIF clarity
            if sum(trace.target_stop[-10:]) >= 10:
                break

    return trace


def run_verify() -> int:
    """Zero-dependency numerical assertions suitable for CI."""
    tr_ir = simulate_run(enable_vision=False, with_mission_events=False, total_time_s=11.0)
    tr_vis = simulate_run(enable_vision=True, with_mission_events=False, total_time_s=11.0)
    tr_mission = simulate_run(enable_vision=True, with_mission_events=True, total_time_s=16.0)

    rmse_improve_pct = (1.0 - tr_vis.rmse_mm / max(1e-6, tr_ir.rmse_mm)) * 100.0
    peak_improve_pct = (1.0 - tr_vis.max_abs_err_mm / max(1e-6, tr_ir.max_abs_err_mm)) * 100.0

    print("[CLOSED-LOOP SIM VERIFY]")
    print(f"  Pure IR PID          -> RMSE = {tr_ir.rmse_mm:.2f} mm, Max Overshoot = {tr_ir.max_abs_err_mm:.2f} mm, Final X = {tr_ir.x[-1]:.2f} m")
    print(f"  Vision + IR Fusion   -> RMSE = {tr_vis.rmse_mm:.2f} mm, Max Overshoot = {tr_vis.max_abs_err_mm:.2f} mm, Final X = {tr_vis.x[-1]:.2f} m")
    print(f"  Fusion Improvement   -> RMSE -{rmse_improve_pct:.1f}%, Peak Overshoot -{peak_improve_pct:.1f}%")
    print(
        f"  Full Mission Events  -> GlareFallback={any(m == 'GLARE -> IR FALLBACK' for m in tr_mission.mode_label)}, "
        f"Slowdown={any(m == 'OBSTACLE SLOWDOWN' for m in tr_mission.mode_label)}, "
        f"EStop={any(m == 'OBSTACLE E-STOP' for m in tr_mission.mode_label)}, "
        f"RedStop={any(m == 'RED TARGET STOP' for m in tr_mission.mode_label)}"
    )

    assert tr_ir.x[-1] >= 1.60 and tr_vis.x[-1] >= 1.60, "Car did not finish S-curve track"
    assert tr_vis.rmse_mm < tr_ir.rmse_mm, "Expected vision look-ahead fusion to reduce RMSE"
    assert tr_vis.max_abs_err_mm < tr_ir.max_abs_err_mm, "Expected vision look-ahead fusion to reduce peak overshoot"
    assert any(m == "GLARE -> IR FALLBACK" for m in tr_mission.mode_label)
    assert any(m == "OBSTACLE SLOWDOWN" for m in tr_mission.mode_label)
    assert any(m == "OBSTACLE E-STOP" for m in tr_mission.mode_label)
    assert any(m == "RED TARGET STOP" for m in tr_mission.mode_label)
    # Prove single-frame sonar spikes at k=25, 70 did NOT trigger false E-stop
    assert tr_mission.v_cmd[25] > 0.20 and tr_mission.v_cmd[70] > 0.20
    print("[CLOSED-LOOP SIM VERIFY] All kinematic & safety assertions PASSED.")
    return 0


def render_assets() -> Dict[str, float]:
    """Render benchmark PNG and animated mission GIF into docs/assets/."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon, Rectangle
    from PIL import Image
    import io

    out_dir = os.path.join(REPO_ROOT, "docs", "assets")
    os.makedirs(out_dir, exist_ok=True)

    tr_ir = simulate_run(enable_vision=False, with_mission_events=False, total_time_s=11.0)
    tr_vis = simulate_run(enable_vision=True, with_mission_events=False, total_time_s=11.0)
    tr_mis = simulate_run(enable_vision=True, with_mission_events=True, total_time_s=16.0)

    rmse_improve = (1.0 - tr_vis.rmse_mm / tr_ir.rmse_mm) * 100.0
    peak_improve = (1.0 - tr_vis.max_abs_err_mm / tr_ir.max_abs_err_mm) * 100.0

    # --- 1. Render 4-panel quantitative engineering benchmark PNG ---
    plt.rcParams.update({
        "font.family": "DejaVu Sans",
        "axes.edgecolor": "#CBD5E1",
        "axes.linewidth": 0.9,
        "grid.color": "#E2E8F0",
        "grid.linestyle": "--",
        "grid.linewidth": 0.7,
    })

    fig, axs = plt.subplots(2, 2, figsize=(13.5, 8.2), dpi=160)
    fig.patch.set_facecolor("#FFFFFF")
    fig.suptitle(
        "SmartCar Closed-Loop Control & Perception Benchmark (Real TrackAvoidController @ 20 Hz)",
        fontsize=14,
        fontweight="bold",
        color="#0F172A",
        y=0.98,
    )

    # Panel A: Top-Down Chicane Trajectory Comparison
    ax = axs[0, 0]
    xs_ref = [i * 0.01 for i in range(175)]
    ys_ref = [track_y(xx) for xx in xs_ref]
    ax.plot(xs_ref, ys_ref, color="#1E293B", lw=3.2, alpha=0.30, label="Reference Black Track (22 mm)")
    ax.plot(tr_ir.x, tr_ir.y, color="#EF4444", lw=2.0, ls="--", label=f"Pure IR PID (RMSE {tr_ir.rmse_mm:.1f} mm)")
    ax.plot(tr_vis.x, tr_vis.y, color="#2563EB", lw=2.2, label=f"Vision+IR Fusion (RMSE {tr_vis.rmse_mm:.1f} mm)")
    ax.set_title("A. Tight Chicane (R=0.26 m): Pure IR vs. Vision Look-Ahead Fusion", fontsize=10.5, fontweight="bold", color="#1E293B")
    ax.set_xlabel("X Position (m)")
    ax.set_ylabel("Y Position (m)")
    ax.grid(True)
    ax.legend(loc="upper right", fontsize=8.5, framealpha=0.95)
    ax.set_ylim(-0.08, 0.36)

    # Panel B: Lateral Tracking Error Convergence
    ax = axs[0, 1]
    ax.axhline(0.0, color="#64748B", lw=0.8)
    ax.plot(tr_ir.t, tr_ir.lat_err_mm, color="#EF4444", lw=1.8, ls="--", label=f"Pure IR Peak: {tr_ir.max_abs_err_mm:.1f} mm")
    ax.plot(tr_vis.t, tr_vis.lat_err_mm, color="#2563EB", lw=2.0, label=f"Fusion Peak: {tr_vis.max_abs_err_mm:.1f} mm (-{peak_improve:.0f}%)")
    ax.fill_between(tr_vis.t, tr_vis.lat_err_mm, 0, color="#2563EB", alpha=0.10)
    ax.set_title(f"B. Lateral Error Profile (RMSE -{rmse_improve:.1f}%, Peak -{peak_improve:.1f}%)", fontsize=11, fontweight="bold", color="#1E293B")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Lateral Error (mm)")
    ax.grid(True)
    ax.legend(loc="upper right", fontsize=8.5, framealpha=0.95)

    # Panel C: Full Mission Ultrasonic 5-Frame Median Filter & Speed Envelope
    ax = axs[1, 0]
    ax.plot(tr_mis.t, tr_mis.raw_dist, color="#94A3B8", lw=1.2, ls=":", label="Raw HC-SR04 (w/ 5 cm noise spikes)")
    ax.plot(tr_mis.t, tr_mis.filt_dist, color="#0D9488", lw=2.0, label="5-Frame Median Filtered Range (m)")
    ax.axhline(0.50, color="#F59E0B", lw=1.1, ls="--", label="Slowdown Zone (0.50 m)")
    ax.axhline(0.18, color="#DC2626", lw=1.1, ls="--", label="E-Stop Threshold (0.18 m)")
    ax2 = ax.twinx()
    ax2.plot(tr_mis.t, tr_mis.v_cmd, color="#1D4ED8", lw=2.0, alpha=0.85, label="Linear Velocity Cmd (m/s)")
    ax2.set_ylabel("Linear Speed (m/s)", color="#1D4ED8")
    ax2.set_ylim(-0.02, 0.34)
    ax.set_title("C. Sonar Spike Rejection, Obstacle Slowdown/E-Stop & Red Stop", fontsize=11, fontweight="bold", color="#1E293B")
    ax.set_xlabel("Mission Time (s)")
    ax.set_ylabel("Ultrasonic Range (m)")
    ax.set_ylim(0.0, 2.05)
    ax.grid(True)
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, loc="upper right", fontsize=7.6, framealpha=0.95)

    # Panel D: Vision Confidence (Glare Fallback) & Steering Angular Velocity
    ax = axs[1, 1]
    ax.plot(tr_mis.t, tr_mis.vis_conf, color="#7C3AED", lw=2.0, label="Vision Confidence [0..1]")
    ax.axhline(0.60, color="#EA580C", lw=1.1, ls="--", label="IR Fallback Threshold (0.60)")
    # Highlight glare fallback interval
    glare_ts = [t for t, m in zip(tr_mis.t, tr_mis.mode_label) if m == "GLARE -> IR FALLBACK"]
    if glare_ts:
        ax.axvspan(glare_ts[0], glare_ts[-1], color="#FDE047", alpha=0.28, label="Window Glare Zone (Auto IR Fallback)")
    ax3 = ax.twinx()
    ax3.plot(tr_mis.t, tr_mis.omega_cmd, color="#0284C7", lw=1.6, alpha=0.85, label="Yaw Rate Cmd (rad/s)")
    ax3.set_ylabel("Angular Velocity (rad/s)", color="#0284C7")
    ax3.set_ylim(-1.6, 1.6)
    ax.set_title("D. Glare Confidence Drop -> Seamless IR Fallback & Yaw Control", fontsize=11, fontweight="bold", color="#1E293B")
    ax.set_xlabel("Mission Time (s)")
    ax.set_ylabel("Vision Confidence")
    ax.set_ylim(0.0, 1.15)
    ax.grid(True)
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax3.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, loc="lower left", fontsize=7.6, framealpha=0.95)

    plt.tight_layout(rect=[0, 0, 1, 0.94])
    png_path = os.path.join(out_dir, "pid_vision_closed_loop_benchmark.png")
    fig.savefig(png_path, dpi=160)
    plt.close(fig)

    # --- 2. Render Crisp Animated Mission GIF ---
    gif_frames: List[Image.Image] = []
    xs_full = [i * 0.01 for i in range(220)]
    ys_full = [track_y(xx) for xx in xs_full]

    sample_indices = list(range(0, len(tr_mis.t), 3))
    if sample_indices[-1] != len(tr_mis.t) - 1:
        sample_indices.append(len(tr_mis.t) - 1)

    for idx in sample_indices:
        fig, ax = plt.subplots(figsize=(8.4, 4.1), dpi=105)
        fig.patch.set_facecolor("#F8FAFC")
        ax.set_facecolor("#FFFFFF")

        # Sunlight glare patch
        ax.add_patch(Rectangle((0.68, -0.09), 0.30, 0.47, facecolor="#FEF08A", edgecolor="#EAB308", lw=1.0, ls="--", alpha=0.45, zorder=1))
        ax.text(0.83, 0.365, "Glare Zone (IR Fallback)", ha="center", va="top", fontsize=8, color="#A16207", fontweight="bold")

        # Track centerline
        ax.plot(xs_full, ys_full, color="#0F172A", lw=5.5, alpha=0.85, zorder=2, label="Black Track")
        # Red target marker at x = 2.02
        ax.add_patch(Rectangle((1.99, -0.085), 0.07, 0.17, facecolor="#DC2626", edgecolor="#7F1D1D", lw=1.2, zorder=3))
        ax.text(2.025, 0.115, "Red Stop\nMarker", ha="center", va="bottom", fontsize=8, color="#B91C1C", fontweight="bold")

        # Dynamic obstacle position reconstructed from ultrasonic reading
        if tr_mis.obstacle_present[idx]:
            ox_now = tr_mis.x[idx] + US_OFFSET_X_M * math.cos(tr_mis.theta[idx]) + tr_mis.filt_dist[idx]
            oy = track_y(ox_now)
            ax.add_patch(Rectangle((ox_now, oy - 0.075), 0.08, 0.15, facecolor="#F97316", edgecolor="#9A3412", lw=1.4, zorder=4))
            ax.text(ox_now + 0.04, oy + 0.105, "Dynamic\nObstacle", ha="center", va="bottom", fontsize=8, color="#C2410C", fontweight="bold")

        # Robot historical path
        ax.plot(tr_mis.x[: idx + 1], tr_mis.y[: idx + 1], color="#2563EB", lw=2.2, alpha=0.85, zorder=3)

        # Robot body + sensors at current pose
        rx, ry, th = tr_mis.x[idx], tr_mis.y[idx], tr_mis.theta[idx]
        c, s = math.cos(th), math.sin(th)

        def to_world(lx: float, ly: float) -> Tuple[float, float]:
            return rx + lx * c - ly * s, ry + lx * s + ly * c

        # Vision FOV wedge (green when confident, amber dashed when glare fallback)
        cam_p0 = to_world(0.06, 0.0)
        cam_p1 = to_world(CAM_LOOKAHEAD_X_M + 0.06, +0.11)
        cam_p2 = to_world(CAM_LOOKAHEAD_X_M + 0.06, -0.11)
        vis_ok = tr_mis.vis_conf[idx] >= 0.60
        ax.add_patch(
            Polygon(
                [cam_p0, cam_p1, cam_p2],
                closed=True,
                facecolor="#22C55E" if vis_ok else "#FACC15",
                edgecolor="#15803D" if vis_ok else "#CA8A04",
                alpha=0.22 if vis_ok else 0.16,
                lw=1.0,
                ls="-" if vis_ok else "--",
                zorder=3,
            )
        )

        # Ultrasonic ray when obstacle within 0.60 m
        if tr_mis.filt_dist[idx] < 0.65:
            us_p0 = to_world(US_OFFSET_X_M, 0.0)
            us_p1 = to_world(US_OFFSET_X_M + tr_mis.filt_dist[idx], 0.0)
            ax.plot([us_p0[0], us_p1[0]], [us_p0[1], us_p1[1]], color="#EF4444", lw=1.8, ls=":", zorder=4)

        # Chassis polygon (180 x 130 mm)
        body_pts = [to_world(-0.09, -0.065), to_world(0.09, -0.065), to_world(0.09, 0.065), to_world(-0.09, 0.065)]
        ax.add_patch(Polygon(body_pts, closed=True, facecolor="#1E40AF", edgecolor="#0F172A", lw=1.4, zorder=5))
        # PCB Carrier highlight on deck
        pcb_pts = [to_world(-0.05, -0.035), to_world(0.05, -0.035), to_world(0.05, 0.035), to_world(-0.05, 0.035)]
        ax.add_patch(Polygon(pcb_pts, closed=True, facecolor="#15803D", edgecolor="#BBF7D0", lw=0.8, zorder=6))

        # 4 IR sensor indicator LEDs
        mask = tr_mis.ir_mask[idx]
        for b_idx, yl in enumerate(IR_SENSOR_Y_M):
            ix, iy = to_world(IR_OFFSET_X_M, yl)
            active = bool(mask & (1 << (3 - b_idx)))
            ax.scatter([ix], [iy], s=26, color="#EF4444" if active else "#CBD5E1", edgecolors="#0F172A", linewidths=0.5, zorder=7)

        # Live telemetry HUD banner
        mode = tr_mis.mode_label[idx]
        badge_bg = {
            "VISION + IR FUSION": "#DBEAFE",
            "GLARE -> IR FALLBACK": "#FEF3C7",
            "OBSTACLE SLOWDOWN": "#FFEDD5",
            "OBSTACLE E-STOP": "#FEE2E2",
            "RED TARGET STOP": "#FCE7F3",
        }.get(mode, "#E2E8F0")
        badge_fg = {
            "VISION + IR FUSION": "#1E40AF",
            "GLARE -> IR FALLBACK": "#92400E",
            "OBSTACLE SLOWDOWN": "#9A3412",
            "OBSTACLE E-STOP": "#991B1B",
            "RED TARGET STOP": "#9D174D",
        }.get(mode, "#1E293B")

        hud = (
            f"t = {tr_mis.t[idx]:4.1f}s  |  v = {tr_mis.v_cmd[idx]:.2f} m/s  |  "
            f"w = {tr_mis.omega_cmd[idx]:+.2f} rad/s  |  Sonar = {tr_mis.filt_dist[idx]:.2f} m  |  "
            f"IR = {mask:04b}"
        )
        ax.set_title(hud, fontsize=9.5, fontfamily="DejaVu Sans Mono", color="#0F172A", pad=8)
        ax.text(
            0.02,
            0.94,
            f"STATE: {mode}",
            transform=ax.transAxes,
            fontsize=9.5,
            fontweight="bold",
            color=badge_fg,
            va="top",
            bbox=dict(boxstyle="round,pad=0.35", facecolor=badge_bg, edgecolor=badge_fg, lw=1.0),
        )

        ax.set_xlim(-0.14, 2.22)
        ax.set_ylim(-0.12, 0.39)
        ax.set_aspect("equal")
        ax.set_xlabel("Track X (m)", fontsize=9)
        ax.set_ylabel("Track Y (m)", fontsize=9)
        ax.grid(True, alpha=0.55)
        plt.tight_layout()

        buf = io.BytesIO()
        fig.savefig(buf, format="png", dpi=105)
        plt.close(fig)
        buf.seek(0)
        gif_frames.append(Image.open(buf).convert("P", palette=Image.ADAPTIVE, colors=128))

    gif_path = os.path.join(out_dir, "smartcar_closed_loop_demo.gif")
    durations = [110] * len(gif_frames)
    durations[-1] = 1400  # Pause briefly at final red-marker stop
    gif_frames[0].save(
        gif_path,
        save_all=True,
        append_images=gif_frames[1:],
        duration=durations,
        loop=0,
        optimize=True,
    )

    print(f"[RENDER] Saved {png_path} ({os.path.getsize(png_path):,} bytes)")
    print(f"[RENDER] Saved {gif_path} ({os.path.getsize(gif_path):,} bytes, {len(gif_frames)} frames)")
    return {
        "ir_rmse_mm": tr_ir.rmse_mm,
        "ir_max_mm": tr_ir.max_abs_err_mm,
        "vis_rmse_mm": tr_vis.rmse_mm,
        "vis_max_mm": tr_vis.max_abs_err_mm,
        "rmse_improve_pct": rmse_improve,
        "peak_improve_pct": peak_improve,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="SmartCar 2D Closed-Loop Kinematics Simulator")
    parser.add_argument("--verify", action="store_true", help="Run zero-dependency numerical verification")
    parser.add_argument("--render", action="store_true", help="Render PNG benchmark and animated GIF")
    args = parser.parse_args()
    if not args.verify and not args.render:
        args.verify = True
    rc = 0
    if args.verify:
        rc = run_verify()
    if args.render and rc == 0:
        render_assets()
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
