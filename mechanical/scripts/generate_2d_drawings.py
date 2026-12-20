#!/usr/bin/env python3
"""
Parametric 2D Mechanical Engineering Drawing Generator (ISO/GB A3 Title Block, 1:1 mm).

Generates an industrial-standard multi-view dimensioned DXF drawing and high-DPI PNG
preview for all 3 FDM-verified SmartCar mechanical brackets:
  1. ir_4ch_light_shroud        (94.8 x 22.8 x 14.6 mm)
  2. ultrasonic_4deg_mount      (62.0 x 22.10 x 30.16 mm, +4.0 deg pitch)
  3. camera_25deg_pitch_mount   (64.0 x 34.0 x 51.49 mm, -25.0 deg pitch)

Outputs:
  - mechanical/drawings/smartcar_brackets_engineering_drawing.dxf
  - mechanical/drawings/smartcar_brackets_engineering_drawing.png
"""

from __future__ import annotations

import math
import os
import ezdxf
from ezdxf.enums import TextEntityAlignment


REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
OUT_DIR = os.path.join(REPO_ROOT, "mechanical", "drawings")
DXF_PATH = os.path.join(OUT_DIR, "smartcar_brackets_engineering_drawing.dxf")
PNG_PATH = os.path.join(OUT_DIR, "smartcar_brackets_engineering_drawing.png")


def add_rect(msp, x0: float, y0: float, w: float, h: float, layer: str = "OUTLINE") -> None:
    pts = [(x0, y0), (x0 + w, y0), (x0 + w, y0 + h), (x0, y0 + h)]
    msp.add_lwpolyline(pts, close=True, dxfattribs={"layer": layer})


def add_crosshair(msp, cx: float, cy: float, r: float) -> None:
    ext = r + 2.5
    msp.add_line((cx - ext, cy), (cx + ext, cy), dxfattribs={"layer": "CENTER"})
    msp.add_line((cx, cy - ext), (cx, cy + ext), dxfattribs={"layer": "CENTER"})


def add_h_dim(msp, x1: float, x2: float, y_ref: float, offset: float, label: str) -> None:
    y_dim = y_ref + offset
    sign = 1.0 if offset >= 0 else -1.0
    # Extension lines
    msp.add_line((x1, y_ref + sign * 1.0), (x1, y_dim + sign * 2.0), dxfattribs={"layer": "DIM"})
    msp.add_line((x2, y_ref + sign * 1.0), (x2, y_dim + sign * 2.0), dxfattribs={"layer": "DIM"})
    # Dimension line + arrowheads
    msp.add_line((x1, y_dim), (x2, y_dim), dxfattribs={"layer": "DIM"})
    for x_tip, dx in ((x1, +2.2), (x2, -2.2)):
        msp.add_line((x_tip, y_dim), (x_tip + dx, y_dim + 0.8), dxfattribs={"layer": "DIM"})
        msp.add_line((x_tip, y_dim), (x_tip + dx, y_dim - 0.8), dxfattribs={"layer": "DIM"})
    msp.add_text(label, dxfattribs={"layer": "DIM_TEXT", "height": 2.8}).set_placement(
        ((x1 + x2) / 2.0, y_dim + 1.4), align=TextEntityAlignment.BOTTOM_CENTER
    )


def add_v_dim(msp, y1: float, y2: float, x_ref: float, offset: float, label: str) -> None:
    x_dim = x_ref + offset
    sign = 1.0 if offset >= 0 else -1.0
    msp.add_line((x_ref + sign * 1.0, y1), (x_dim + sign * 2.0, y1), dxfattribs={"layer": "DIM"})
    msp.add_line((x_ref + sign * 1.0, y2), (x_dim + sign * 2.0, y2), dxfattribs={"layer": "DIM"})
    msp.add_line((x_dim, y1), (x_dim, y2), dxfattribs={"layer": "DIM"})
    for y_tip, dy in ((y1, +2.2), (y2, -2.2)):
        msp.add_line((x_dim, y_tip), (x_dim + 0.8, y_tip + dy), dxfattribs={"layer": "DIM"})
        msp.add_line((x_dim, y_tip), (x_dim - 0.8, y_tip + dy), dxfattribs={"layer": "DIM"})
    msp.add_text(label, dxfattribs={"layer": "DIM_TEXT", "height": 2.8, "rotation": 90.0}).set_placement(
        (x_dim - 1.4, (y1 + y2) / 2.0), align=TextEntityAlignment.BOTTOM_CENTER
    )


def add_callout(msp, px: float, py: float, tx: float, ty: float, label: str) -> None:
    msp.add_line((px, py), (tx, ty), dxfattribs={"layer": "DIM"})
    tail = 14.0 if tx >= px else -14.0
    msp.add_line((tx, ty), (tx + tail, ty), dxfattribs={"layer": "DIM"})
    align = TextEntityAlignment.BOTTOM_LEFT if tx >= px else TextEntityAlignment.BOTTOM_RIGHT
    msp.add_text(label, dxfattribs={"layer": "DIM_TEXT", "height": 2.5}).set_placement(
        (tx + (1.0 if tx >= px else -1.0), ty + 1.0), align=align
    )


def draw_sheet_border_and_titleblock(msp, w: float = 420.0, h: float = 297.0) -> None:
    """Standard ISO A3 landscape frame (420 x 297 mm) with engineering title block."""
    add_rect(msp, 0, 0, w, h, "BORDER")
    add_rect(msp, 10, 10, w - 20, h - 20, "BORDER")

    # Section divider lines for 3 brackets
    msp.add_line((10, 152), (410, 152), dxfattribs={"layer": "GRID"})
    msp.add_line((210, 152), (210, 287), dxfattribs={"layer": "GRID"})

    # Title block at bottom right (145 x 44 mm)
    tb_x, tb_y, tb_w, tb_h = 265.0, 10.0, 145.0, 44.0
    add_rect(msp, tb_x, tb_y, tb_w, tb_h, "BORDER")
    msp.add_line((tb_x, tb_y + 14), (tb_x + tb_w, tb_y + 14), dxfattribs={"layer": "BORDER"})
    msp.add_line((tb_x, tb_y + 28), (tb_x + tb_w, tb_y + 28), dxfattribs={"layer": "BORDER"})
    msp.add_line((tb_x + 72, tb_y), (tb_x + 72, tb_y + 28), dxfattribs={"layer": "BORDER"})
    msp.add_line((tb_x + 112, tb_y), (tb_x + 112, tb_y + 14), dxfattribs={"layer": "BORDER"})

    msp.add_text("SMARTCAR 3D-PRINTABLE BRACKETS KIT (3 PARTS)", dxfattribs={"layer": "TITLE", "height": 3.6}).set_placement(
        (tb_x + 4, tb_y + 34), align=TextEntityAlignment.MIDDLE_LEFT
    )
    msp.add_text("Author: c", dxfattribs={"layer": "DIM_TEXT", "height": 2.7}).set_placement(
        (tb_x + 4, tb_y + 21), align=TextEntityAlignment.MIDDLE_LEFT
    )
    msp.add_text("Material: Matte Black PLA / PETG", dxfattribs={"layer": "DIM_TEXT", "height": 2.7}).set_placement(
        (tb_x + 76, tb_y + 21), align=TextEntityAlignment.MIDDLE_LEFT
    )
    msp.add_text("Tolerance: ISO 2768-m (FDM +/-0.20 mm)", dxfattribs={"layer": "DIM_TEXT", "height": 2.5}).set_placement(
        (tb_x + 4, tb_y + 7), align=TextEntityAlignment.MIDDLE_LEFT
    )
    msp.add_text("Scale 1:1", dxfattribs={"layer": "DIM_TEXT", "height": 2.7}).set_placement(
        (tb_x + 76, tb_y + 7), align=TextEntityAlignment.MIDDLE_LEFT
    )
    msp.add_text("Units: mm", dxfattribs={"layer": "DIM_TEXT", "height": 2.7}).set_placement(
        (tb_x + 116, tb_y + 7), align=TextEntityAlignment.MIDDLE_LEFT
    )

    # General manufacturing notes box (bottom left)
    nx, ny = 16.0, 16.0
    notes = [
        "GENERAL MANUFACTURING NOTES (FDM 0-DFM VERIFIED):",
        "1. Print Orientation: Flat mounting base on Z=0 bed; 0 supports required.",
        "2. Slicer Spec: 0.4 mm nozzle, 0.20 mm layer height, 3 walls, 20% gyroid infill.",
        "3. All M3 clearance bores = DIA 3.4 mm (+0.4 mm); M2.5 bores = DIA 2.7 mm.",
        "4. Source B-Rep Solids: mechanical/*.step (ISO-10303-21, OpenCASCADE verified).",
    ]
    for idx, line in enumerate(notes):
        h_txt = 3.0 if idx == 0 else 2.5
        msp.add_text(line, dxfattribs={"layer": "TITLE" if idx == 0 else "DIM_TEXT", "height": h_txt}).set_placement(
            (nx, ny + 32 - idx * 6.5), align=TextEntityAlignment.MIDDLE_LEFT
        )


def draw_part1_ir_shroud(msp) -> None:
    """Zone 1 (Top-Left): 4-Ch IR Anti-Glare Light Shroud (94.8 x 22.8 x 14.6 mm)."""
    msp.add_text("PART 1: 4-CH IR ANTI-GLARE SHROUD (ir_4ch_light_shroud.step)", dxfattribs={"layer": "TITLE", "height": 3.5}).set_placement(
        (16, 279), align=TextEntityAlignment.MIDDLE_LEFT
    )

    # Top View centered at (92, 238)
    cx, cy = 92.0, 238.0
    ow, od = 72.8, 22.8
    ear_w, ear_d = 11.0, 14.0
    # Main shroud rectangle + left/right mounting ears
    add_rect(msp, cx - ow / 2.0, cy - od / 2.0, ow, od, "OUTLINE")
    add_rect(msp, cx - ow / 2.0 - ear_w, cy - ear_d / 2.0, ear_w, ear_d, "OUTLINE")
    add_rect(msp, cx + ow / 2.0, cy - ear_d / 2.0, ear_w, ear_d, "OUTLINE")
    # 4 internal optical chambers (hidden lines from top) + 4 top pot tuning holes (DIA 6.0)
    for ch_x in (-24.0, -8.0, 8.0, 24.0):
        add_rect(msp, cx + ch_x - 7.0, cy - 9.0, 14.0, 18.0, "HIDDEN")
        msp.add_circle((cx + ch_x, cy - 3.0), 3.0, dxfattribs={"layer": "OUTLINE"})
        add_crosshair(msp, cx + ch_x, cy - 3.0, 3.0)
    # 2x M3 ear mounting holes (pitch 82.8 mm, DIA 3.4 mm)
    for sx in (-41.4, +41.4):
        msp.add_circle((cx + sx, cy), 1.7, dxfattribs={"layer": "OUTLINE"})
        add_crosshair(msp, cx + sx, cy, 1.7)
    # Rear 18x6 cable egress notch
    add_rect(msp, cx - 9.0, cy - od / 2.0, 18.0, 2.4, "HIDDEN")

    add_h_dim(msp, cx - 47.4, cx + 47.4, cy + od / 2.0, +13.0, "94.8")
    add_h_dim(msp, cx - 41.4, cx + 41.4, cy + od / 2.0, +6.5, "82.8 (M3 PITCH)")
    add_v_dim(msp, cy - od / 2.0, cy + od / 2.0, cx - 47.4, -9.0, "22.8")
    add_callout(msp, cx + 41.4, cy + 1.7, cx + 52.0, cy + 11.0, "2x DIA 3.4 (M3)")
    add_callout(msp, cx + 24.0, cy - 6.0, cx + 38.0, cy - 16.0, "4x DIA 6.0 POT ACCESS")

    # Front Elevation View below Top View at y_base = 174
    fx, fy = cx, 174.0
    add_rect(msp, fx - 47.4, fy, 94.8, 3.2, "OUTLINE")
    add_rect(msp, fx - ow / 2.0, fy, ow, 14.6, "OUTLINE")
    # Internal chamber hidden walls
    for ch_x in (-24.0, -8.0, 8.0, 24.0):
        add_rect(msp, fx + ch_x - 7.0, fy + 2.6, 14.0, 12.0, "HIDDEN")
    add_h_dim(msp, fx - 24.0, fx - 8.0, fy, -8.0, "16.0 TYP")
    add_v_dim(msp, fy, fy + 14.6, fx + 47.4, +9.0, "14.6")
    add_callout(msp, fx - 16.0, fy + 8.6, fx - 44.0, fy + 21.0, "3x 2.0 mm BAFFLES")
    msp.add_text("TOP VIEW", dxfattribs={"layer": "DIM_TEXT", "height": 2.6}).set_placement((cx, 219), align=TextEntityAlignment.MIDDLE_CENTER)
    msp.add_text("FRONT SECTION VIEW (PRINT BASE AT Z=0)", dxfattribs={"layer": "DIM_TEXT", "height": 2.6}).set_placement((fx, 159), align=TextEntityAlignment.MIDDLE_CENTER)


def draw_part2_ultrasonic_mount(msp) -> None:
    """Zone 2 (Top-Right): HC-SR04 +4 deg Upward Mount (62.0 x 22.10 x 30.16 mm)."""
    msp.add_text("PART 2: HC-SR04 +4 DEG UPWARD MOUNT (ultrasonic_4deg_mount.step)", dxfattribs={"layer": "TITLE", "height": 3.5}).set_placement(
        (216, 279), align=TextEntityAlignment.MIDDLE_LEFT
    )

    # Front View centered at (268, 224)
    fx, fy = 268.0, 224.0
    add_rect(msp, fx - 31.0, fy, 62.0, 3.6, "OUTLINE")
    add_rect(msp, fx - 29.0, fy + 3.6, 58.0, 26.56, "OUTLINE")
    # Twin side gusset ribs flush with outer X
    add_rect(msp, fx - 29.0, fy + 3.6, 4.0, 20.0, "HIDDEN")
    add_rect(msp, fx + 25.0, fy + 3.6, 4.0, 20.0, "HIDDEN")
    # Dual HC-SR04 transducer bores (DIA 16.6, pitch 26.0, Z=15.5)
    for tx in (-13.0, +13.0):
        msp.add_circle((fx + tx, fy + 15.5), 8.3, dxfattribs={"layer": "OUTLINE"})
        add_crosshair(msp, fx + tx, fy + 15.5, 8.3)
    # Top crystal notch (10x4.6) and bottom 4-pin header slot (11.5x4.2)
    add_rect(msp, fx - 5.0, fy + 26.6, 10.0, 3.56, "OUTLINE")
    add_rect(msp, fx - 5.75, fy + 3.6, 11.5, 4.2, "OUTLINE")

    add_h_dim(msp, fx - 31.0, fx + 31.0, fy + 30.16, +12.0, "62.0")
    add_h_dim(msp, fx - 13.0, fx + 13.0, fy + 30.16, +5.5, "26.0")
    add_v_dim(msp, fy, fy + 30.16, fx - 31.0, -9.0, "30.16")
    add_callout(msp, fx + 13.0 + 5.9, fy + 15.5 + 5.9, fx + 34.0, fy + 27.0, "2x DIA 16.6 +/-0.2")

    # Right Side View (showing +4 deg upward tilt & trapezoidal gusset) at (358, 224)
    sx, sy = 358.0, 224.0
    tilt = math.radians(4.0)
    # Base flange (depth 22.0, thickness 3.6)
    add_rect(msp, sx - 11.0, sy, 22.0, 3.6, "OUTLINE")
    # Tilted faceplate (+4 deg leaning slightly back toward -X so right/+front face aims +4 deg UP)
    plate_pts = [
        (sx + 11.0, sy + 3.6),
        (sx + 11.0 - 26.56 * math.sin(tilt), sy + 3.6 + 26.56 * math.cos(tilt)),
        (sx + 11.0 - 3.6 - 26.56 * math.sin(tilt), sy + 3.6 + 26.56 * math.cos(tilt)),
        (sx + 11.0 - 3.6, sy + 3.6),
    ]
    msp.add_lwpolyline(plate_pts, close=True, dxfattribs={"layer": "OUTLINE"})
    # Gusset trapezoid
    rib_pts = [(sx - 11.0, sy + 3.6), (sx - 11.0, sy + 7.6), (sx + 3.5, sy + 23.6), (sx + 7.6, sy + 23.6), (sx + 8.5, sy + 3.6)]
    msp.add_lwpolyline(rib_pts, close=True, dxfattribs={"layer": "OUTLINE"})
    # Reference vertical + +4 deg acoustic axis arrow
    msp.add_line((sx + 11.0, sy + 3.6), (sx + 11.0, sy + 34.0), dxfattribs={"layer": "CENTER"})
    add_h_dim(msp, sx - 11.0, sx + 11.0, sy, -7.5, "22.1")
    add_callout(msp, sx + 9.2, sy + 28.0, sx + 16.0, sy + 34.0, "+4.0 DEG PITCH")

    # Top View below Front View at (268, 183)
    ty = 183.0
    add_rect(msp, fx - 31.0, ty - 11.0, 62.0, 22.0, "OUTLINE")
    add_rect(msp, fx - 29.0, ty + 7.4, 58.0, 3.6, "OUTLINE")
    for mx in (-17.0, +17.0):
        msp.add_circle((fx + mx, ty - 3.5), 1.7, dxfattribs={"layer": "OUTLINE"})
        add_crosshair(msp, fx + mx, ty - 3.5, 1.7)
    add_h_dim(msp, fx - 17.0, fx + 17.0, ty - 11.0, -7.5, "34.0 (2x M3 DIA 3.4)")
    msp.add_text("FRONT VIEW", dxfattribs={"layer": "DIM_TEXT", "height": 2.6}).set_placement((fx, 217), align=TextEntityAlignment.MIDDLE_CENTER)
    msp.add_text("SIDE VIEW", dxfattribs={"layer": "DIM_TEXT", "height": 2.6}).set_placement((sx, 211), align=TextEntityAlignment.MIDDLE_CENTER)
    msp.add_text("TOP VIEW", dxfattribs={"layer": "DIM_TEXT", "height": 2.6}).set_placement((fx, 157), align=TextEntityAlignment.MIDDLE_CENTER)


def draw_part3_camera_mount(msp) -> None:
    """Zone 3 (Bottom Span): USB Camera 25 deg Downward Pitch Mount (64.0 x 34.0 x 51.49 mm)."""
    msp.add_text("PART 3: USB MONOCULAR CAMERA -25 DEG LOOK-AHEAD MOUNT (camera_25deg_pitch_mount.step)", dxfattribs={"layer": "TITLE", "height": 3.5}).set_placement(
        (16, 144), align=TextEntityAlignment.MIDDLE_LEFT
    )

    # Front View centered at (80, 74)
    fx, fy = 80.0, 74.0
    add_rect(msp, fx - 32.0, fy, 64.0, 3.6, "OUTLINE")
    add_rect(msp, fx - 22.0, fy + 3.6, 44.0, 47.89, "OUTLINE")
    # Rear cross-brace with 12x5.6 USB notch
    add_rect(msp, fx - 18.0, fy + 3.6, 36.0, 9.0, "HIDDEN")
    add_rect(msp, fx - 6.0, fy + 7.6, 12.0, 5.0, "HIDDEN")
    # Central M12 lens bore (DIA 17.0) + 4x M2.5 mounting holes (28x28 pitch projected)
    lens_y = fy + 32.6
    msp.add_circle((fx, lens_y), 8.5, dxfattribs={"layer": "OUTLINE"})
    add_crosshair(msp, fx, lens_y, 8.5)
    dz_proj = 14.0 * math.cos(math.radians(25.0))
    for mx in (-14.0, +14.0):
        for mz in (-dz_proj, +dz_proj):
            msp.add_circle((fx + mx, lens_y + mz), 1.35, dxfattribs={"layer": "OUTLINE"})
            add_crosshair(msp, fx + mx, lens_y + mz, 1.35)

    add_h_dim(msp, fx - 32.0, fx + 32.0, fy + 51.49, +10.0, "64.0")
    add_h_dim(msp, fx - 14.0, fx + 14.0, fy + 51.49, +4.0, "28.0 (M2.5)")
    add_v_dim(msp, fy, fy + 51.49, fx - 32.0, -9.5, "51.49")
    add_callout(msp, fx + 6.0, lens_y + 6.0, fx + 28.0, lens_y + 12.0, "DIA 17.0 (M12 LENS)")
    add_callout(msp, fx + 14.0, lens_y - dz_proj, fx + 28.0, lens_y - 16.0, "4x DIA 2.7 (M2.5)")

    # Side Profile View (showing exact -25 deg downward look-ahead pitch!) at (185, 74)
    sx, sy = 185.0, 74.0
    p_rad = math.radians(25.0)
    cam_cy, cam_cz = 2.0, 32.6

    def fp_pt(yl: float, zl: float):
        return (
            sx + cam_cy + yl * math.cos(p_rad) + zl * math.sin(p_rad),
            sy + cam_cz - yl * math.sin(p_rad) + zl * math.cos(p_rad),
        )

    fb = fp_pt(+1.8, -20.0)
    ft = fp_pt(+1.8, +20.0)
    bt = fp_pt(-1.8, +20.0)
    add_rect(msp, sx - 17.0, sy, 34.0, 3.6, "OUTLINE")
    side_pts = [
        (sx - 15.0, sy + 3.6),
        (fb[0], sy + 3.6),
        fb,
        ft,
        bt,
        (bt[0] - 7.5, bt[1]),
        (sx - 15.0, sy + 11.6),
    ]
    msp.add_lwpolyline(side_pts, close=True, dxfattribs={"layer": "OUTLINE"})
    # Optical axis normal line (-25 deg downward)
    oc = (sx + cam_cy, sy + cam_cz)
    msp.add_line(oc, (oc[0] + 24.0 * math.cos(p_rad), oc[1] - 24.0 * math.sin(p_rad)), dxfattribs={"layer": "CENTER"})
    msp.add_line(oc, (oc[0] + 24.0, oc[1]), dxfattribs={"layer": "CENTER"})
    add_h_dim(msp, sx - 17.0, sx + 17.0, sy, -7.5, "34.0")
    add_callout(msp, oc[0] + 18.0 * math.cos(p_rad), oc[1] - 18.0 * math.sin(p_rad), sx + 22.0, sy + 16.0, "-25.0 DEG OPTICAL AXIS")

    # Top View at (308, 98)
    tx, ty = 308.0, 98.0
    add_rect(msp, tx - 32.0, ty - 17.0, 64.0, 34.0, "OUTLINE")
    add_rect(msp, tx - 22.0, ty - 15.0, 4.0, 27.1, "OUTLINE")
    add_rect(msp, tx + 18.0, ty - 15.0, 4.0, 27.1, "OUTLINE")
    add_rect(msp, tx - 22.0, ty - 15.0, 44.0, 3.6, "OUTLINE")
    for bx in (-27.0, +27.0):
        msp.add_circle((tx + bx, ty), 1.7, dxfattribs={"layer": "OUTLINE"})
        add_crosshair(msp, tx + bx, ty, 1.7)
    add_h_dim(msp, tx - 27.0, tx + 27.0, ty + 17.0, +8.0, "54.0 (2x M3 DIA 3.4)")
    add_v_dim(msp, ty - 17.0, ty + 17.0, tx + 32.0, +9.0, "34.0")
    msp.add_text("FRONT VIEW", dxfattribs={"layer": "DIM_TEXT", "height": 2.6}).set_placement((fx, 62), align=TextEntityAlignment.MIDDLE_CENTER)
    msp.add_text("RIGHT SIDE VIEW (SELF-SUPPORTING 25 DEG)", dxfattribs={"layer": "DIM_TEXT", "height": 2.6}).set_placement((sx, 62), align=TextEntityAlignment.MIDDLE_CENTER)
    msp.add_text("TOP VIEW (OPEN OUTER M3 EARS)", dxfattribs={"layer": "DIM_TEXT", "height": 2.6}).set_placement((tx, 74), align=TextEntityAlignment.MIDDLE_CENTER)


def render_dxf_to_png(doc, png_path: str) -> None:
    """Render DXF sheet cleanly to high-DPI white-paper ISO blueprint PNG via matplotlib."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from ezdxf.addons.drawing import RenderContext, Frontend
    from ezdxf.addons.drawing.config import BackgroundPolicy, ColorPolicy, Configuration
    from ezdxf.addons.drawing.matplotlib import MatplotlibBackend

    fig = plt.figure(figsize=(15.0, 10.6), dpi=180)
    ax = fig.add_axes([0.01, 0.01, 0.98, 0.98])
    fig.patch.set_facecolor("#FFFFFF")
    ax.set_facecolor("#FFFFFF")
    ctx = RenderContext(doc)
    cfg = Configuration(background_policy=BackgroundPolicy.WHITE, color_policy=ColorPolicy.COLOR)
    out = MatplotlibBackend(ax)
    Frontend(ctx, out, config=cfg).draw_layout(doc.modelspace(), finalize=True)
    ax.set_xlim(-5, 425)
    ax.set_ylim(-5, 302)
    ax.set_aspect("equal")
    ax.axis("off")
    fig.savefig(png_path, dpi=180, facecolor="#FFFFFF")
    plt.close(fig)


def main() -> int:
    os.makedirs(OUT_DIR, exist_ok=True)
    doc = ezdxf.new("R2010", setup=True)
    doc.units = ezdxf.units.MM

    # Standard CAD layers: ACI 7 maps to black on white paper & white on dark CAD canvas
    doc.layers.add("BORDER", color=7, lineweight=50)
    doc.layers.add("GRID", color=8, linetype="DASHED", lineweight=18)
    doc.layers.add("OUTLINE", color=7, lineweight=35)
    doc.layers.add("HIDDEN", color=5, linetype="DASHED", lineweight=18)
    doc.layers.add("CENTER", color=1, linetype="CENTER", lineweight=15)
    doc.layers.add("DIM", color=150, lineweight=18)
    doc.layers.add("DIM_TEXT", color=150, lineweight=20)
    doc.layers.add("TITLE", color=7, lineweight=35)

    msp = doc.modelspace()
    draw_sheet_border_and_titleblock(msp)
    draw_part1_ir_shroud(msp)
    draw_part2_ultrasonic_mount(msp)
    draw_part3_camera_mount(msp)

    doc.saveas(DXF_PATH)
    render_dxf_to_png(doc, PNG_PATH)
    print(f"[DXF] Generated {DXF_PATH} ({os.path.getsize(DXF_PATH):,} bytes)")
    print(f"[PNG] Rendered  {PNG_PATH} ({os.path.getsize(PNG_PATH):,} bytes)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
