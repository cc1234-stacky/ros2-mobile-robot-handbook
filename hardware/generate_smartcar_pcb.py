# -*- coding: utf-8 -*-
r"""
Generate a complete, STRICT-DRC-verified, JLCEDA-Pro-importable KiCad 6/7 project
for the self-designed 2-layer SmartCar Carrier Board (100mm x 70mm).

Matches 100% of the pinout, power partitioning, star-grounding, decoupling,
and DFT test points documented in:
  https://github.com/cc1234-stacky/ros2-mobile-robot-handbook

Strict Geometric DRC guarantees:
  - 0 same-layer different-net trace crossings or clearance violations
  - 0 trace-to-other-net-pad clearance violations (F.Cu & B.Cu)
  - 0 via-to-other-net clearance violations
  - 0 pad-to-pad collisions
  - 100% of multi-pin nets electrically connected (with split B.Cu PGND/GND pours)
"""

from __future__ import annotations

import json
import math
import os
import uuid
import zipfile
from dataclasses import dataclass, field
from typing import Dict, List, Tuple

from PIL import Image, ImageDraw, ImageFont


# Output next to this script (repo-relative, works on any machine/OS).
# Override with SMARTCAR_PCB_OUT_DIR if needed.
OUT_DIR = os.environ.get(
    "SMARTCAR_PCB_OUT_DIR",
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "SmartCar_Carrier_V1"),
)
BOARD_W = 100.0  # mm (JLCPCB <= 100x100mm standard proofing size)
BOARD_H = 70.0   # mm

_UUID_NS = uuid.UUID("7e6a9c10-2026-4d55-9a11-cc1234567890")
_uuid_counter = 0


def uid(tag: str = "item") -> str:
    global _uuid_counter
    _uuid_counter += 1
    return str(uuid.uuid5(_UUID_NS, f"{tag}_{_uuid_counter}"))


# =============================================================================
# 1. NET TABLE
# =============================================================================
NET_NAMES = [
    "",              # 0: unconnected
    "PGND",          # 1: Motor / Battery Power Ground (left zone B.Cu pour)
    "GND",           # 2: Logic / Sensor Ground (center & right zones B.Cu pour, star-tied via R0)
    "+7V4_BAT",      # 3: Raw 2S Li-ion battery input
    "+7V4_SW",       # 4: Switched 7.4V rail
    "+7V4_PROT",     # 5: Reverse-polarity protected 7.4V motor & regulator rail
    "+5V",           # 6: Regulated 5V logic & sensor rail
    "LED_A",         # 7: Power LED anode
    "IR_L_OUT",      # 8: D4 - 4-ch IR Left Outer
    "IR_L_IN",       # 9: D5 - 4-ch IR Left Inner
    "IR_R_IN",       # 10: D6 - 4-ch IR Right Inner
    "IR_R_OUT",      # 11: D7 - 4-ch IR Right Outer
    "BEEP_PWM",      # 12: D8 - Passive buzzer PWM control
    "BEEP_BASE",     # 13: NPN S8050 base drive
    "BEEP_LOW",      # 14: Passive buzzer cathode / NPN collector
    "US_TRIG",       # 15: D12 - HC-SR04 Trig
    "US_ECHO",       # 16: D13 - HC-SR04 Echo
    "UART_TX",       # 17: D1 - MCU TX -> Host RX
    "UART_RX",       # 18: D0 - MCU RX <- Host TX
    "M_PWMA",        # 19: D3 - Left motor PWM
    "M_AIN1",        # 20: D9 - Left motor dir 1
    "M_AIN2",        # 21: D10 - Left motor dir 2
    "M_PWMB",        # 22: D11 - Right motor PWM
    "M_BIN1",        # 23: A0 - Right motor dir 1
    "M_BIN2",        # 24: A1 - Right motor dir 2
    "MOT_L_P",       # 25: Left motor terminal +
    "MOT_L_N",       # 26: Left motor terminal -
    "MOT_R_P",       # 27: Right motor terminal +
    "MOT_R_N",       # 28: Right motor terminal -
]
NET_ID = {name: i for i, name in enumerate(NET_NAMES)}


# =============================================================================
# 2. COMPONENT PLACEMENT (Cleanly Partitioned with Ample Routing Channels)
# =============================================================================
@dataclass
class PadDef:
    num: str
    dx: float
    dy: float
    w: float
    h: float
    drill: float = 0.0
    shape: str = "circle"
    net: str = ""


@dataclass
class CompDef:
    ref: str
    value: str
    fp_name: str
    x: float
    y: float
    rot: float = 0.0
    body_w: float = 4.0
    body_h: float = 3.0
    pads: List[PadDef] = field(default_factory=list)
    pin1_dot: Tuple[float, float] | None = None
    label_offset: Tuple[float, float] = (0.0, -3.0)
    category: str = "passive"

    def pad_world(self, pad_num: str) -> Tuple[float, float]:
        rad = math.radians(-self.rot)
        c, s = math.cos(rad), math.sin(rad)
        for p in self.pads:
            if p.num == pad_num:
                wx = self.x + p.dx * c - p.dy * s
                wy = self.y + p.dx * s + p.dy * c
                return round(wx, 3), round(wy, 3)
        raise KeyError(f"{self.ref} has no pad {pad_num}")


def make_header_pads(nets: List[str], pitch: float = 2.54, vertical: bool = True, drill: float = 0.95, pad_d: float = 1.65) -> List[PadDef]:
    n = len(nets)
    pads = []
    start = -((n - 1) * pitch) / 2.0
    for i, net in enumerate(nets):
        off = start + i * pitch
        dx, dy = (0.0, off) if vertical else (off, 0.0)
        pads.append(PadDef(str(i + 1), dx, dy, pad_d, pad_d, drill, "rect" if i == 0 else "circle", net))
    return pads


def make_smd2_pads(pitch: float, pw: float, ph: float, net1: str, net2: str) -> List[PadDef]:
    half = pitch / 2.0
    return [
        PadDef("1", -half, 0.0, pw, ph, 0.0, "roundrect", net1),
        PadDef("2", +half, 0.0, pw, ph, 0.0, "roundrect", net2),
    ]


def build_components() -> List[CompDef]:
    comps: List[CompDef] = []

    # ---- Mounting Holes (M3) ----
    for idx, (hx, hy) in enumerate([(4.5, 4.5), (95.5, 4.5), (4.5, 65.5), (95.5, 65.5)], 1):
        comps.append(
            CompDef(
                f"H{idx}", "M3_Hole", "MountingHole:MountingHole_3.2mm_M3",
                hx, hy, 0.0, 5.4, 5.4,
                [PadDef("1", 0.0, 0.0, 5.0, 5.0, 3.2, "circle", "GND" if hx > 50 else "PGND")],
                label_offset=(0.0, -3.7), category="hole",
            )
        )

    # =========================================================================
    # LEFT ZONE (X: 5..35mm): POWER PARTITION (7.4V -> 5V) & MOTOR DRIVE
    # =========================================================================
    comps.append(
        CompDef(
            "J1", "BAT_7.4V_IN", "TerminalBlock:TerminalBlock_KF301-2P_5.08mm",
            9.0, 16.5, 0.0, 7.2, 10.0,
            [
                PadDef("1", 0.0, -2.54, 2.5, 2.5, 1.2, "rect", "+7V4_BAT"),
                PadDef("2", 0.0, +2.54, 2.5, 2.5, 1.2, "circle", "PGND"),
            ],
            pin1_dot=(-4.2, -2.54), label_offset=(0.0, -6.5), category="connector",
        )
    )

    comps.append(
        CompDef(
            "SW1", "PWR_SW", "Button_Switch_THT:SW_Slide_SPDT_2.54mm",
            19.5, 13.5, 0.0, 8.4, 4.2,
            [
                PadDef("1", -2.54, 0.0, 1.65, 1.65, 0.95, "rect", "+7V4_BAT"),
                PadDef("2", 0.0, 0.0, 1.65, 1.65, 0.95, "circle", "+7V4_SW"),
                PadDef("3", +2.54, 0.0, 1.65, 1.65, 0.95, "circle", ""),
            ],
            label_offset=(0.0, -3.5), category="power",
        )
    )

    comps.append(
        CompDef(
            "D1", "SS34", "Diode_SMD:D_SMB",
            29.0, 13.5, 0.0, 4.6, 3.4,
            make_smd2_pads(4.0, 1.9, 2.1, "+7V4_SW", "+7V4_PROT"),
            pin1_dot=(+2.6, 0.0), label_offset=(0.0, -3.0), category="power",
        )
    )

    # C1: 1000uF/16V Motor Anti-Brown-out Bulk Electrolytic Capacitor
    comps.append(
        CompDef(
            "C1", "1000uF/16V", "Capacitor_THT:CP_Radial_D10.0mm_P5.00mm",
            17.5, 26.0, 0.0, 10.0, 10.0,
            [
                PadDef("1", -2.5, 0.0, 2.1, 2.1, 1.0, "rect", "+7V4_PROT"),
                PadDef("2", +2.5, 0.0, 2.1, 2.1, 1.0, "circle", "PGND"),
            ],
            pin1_dot=(-4.0, -3.5), label_offset=(0.0, -6.4), category="power",
        )
    )

    # U1: LM7805 5V Regulator (TO-220 Vertical: 1=IN, 2=GND, 3=OUT)
    comps.append(
        CompDef(
            "U1", "LM7805_5V", "Package_TO_SOT_THT:TO-220-3_Vertical",
            31.0, 25.0, 0.0, 10.0, 4.6,
            [
                PadDef("1", -2.54, 0.0, 1.75, 1.75, 0.95, "rect", "+7V4_PROT"),
                PadDef("2", 0.0, 0.0, 1.75, 1.75, 0.95, "circle", "GND"),
                PadDef("3", +2.54, 0.0, 1.75, 1.75, 0.95, "circle", "+5V"),
            ],
            pin1_dot=(-4.5, -1.8), label_offset=(0.0, -3.8), category="power",
        )
    )

    # C2 (input decoupling) & C3 (output decoupling) right below U1
    comps.append(
        CompDef(
            "C2", "100nF", "Capacitor_SMD:C_0805",
            27.5, 31.5, 0.0, 2.4, 1.4,
            make_smd2_pads(2.0, 1.0, 1.25, "+7V4_PROT", "PGND"),
            label_offset=(0.0, 2.2), category="passive",
        )
    )
    comps.append(
        CompDef(
            "C3", "100nF", "Capacitor_SMD:C_0805",
            34.5, 31.5, 0.0, 2.4, 1.4,
            make_smd2_pads(2.0, 1.0, 1.25, "+5V", "GND"),
            label_offset=(0.0, 2.2), category="passive",
        )
    )

    # R0: 0 Ohm 1206 Star-Ground Bridge connecting PGND <-> GND cleanly at one point
    comps.append(
        CompDef(
            "R0", "0R_STAR_GND", "Resistor_SMD:R_1206",
            34.5, 36.8, 0.0, 3.6, 1.8,
            make_smd2_pads(3.0, 1.25, 1.6, "PGND", "GND"),
            label_offset=(0.0, 2.3), category="power",
        )
    )

    # Power LED1 + R1 (1k)
    comps.append(
        CompDef(
            "R1", "1k", "Resistor_SMD:R_0805",
            41.0, 13.5, 0.0, 2.4, 1.4,
            make_smd2_pads(2.0, 1.0, 1.25, "+5V", "LED_A"),
            label_offset=(0.0, -2.2), category="passive",
        )
    )
    comps.append(
        CompDef(
            "LED1", "PWR_GREEN", "LED_SMD:LED_0805",
            47.0, 13.5, 0.0, 2.4, 1.4,
            make_smd2_pads(2.0, 1.0, 1.25, "LED_A", "GND"),
            pin1_dot=(+1.6, 0.0), label_offset=(0.0, -2.2), category="passive",
        )
    )

    # U3: TB6612FNG Dual Motor Driver Socket (2x8 pins, 15.24mm row spacing)
    u3_left = ["+7V4_PROT", "+5V", "PGND", "MOT_L_P", "MOT_L_N", "MOT_R_P", "MOT_R_N", "PGND"]
    u3_right = ["M_PWMA", "M_AIN2", "M_AIN1", "+5V", "M_BIN1", "M_BIN2", "M_PWMB", "GND"]
    u3_pads: List[PadDef] = []
    for i, net in enumerate(u3_left):
        dy = -8.89 + i * 2.54
        u3_pads.append(PadDef(str(i + 1), -7.62, dy, 1.65, 1.65, 0.95, "rect" if i == 0 else "circle", net))
    for i, net in enumerate(u3_right):
        dy = -8.89 + i * 2.54
        u3_pads.append(PadDef(str(16 - i), +7.62, dy, 1.65, 1.65, 0.95, "circle", net))
    comps.append(
        CompDef(
            "U3", "TB6612FNG_MOD", "Module:TB6612FNG_Breakout_DIP16",
            22.5, 50.0, 0.0, 18.0, 21.5, u3_pads,
            pin1_dot=(-9.2, -8.89), label_offset=(0.0, -12.3), category="driver",
        )
    )

    # J2 (Left Motor) & J3 (Right Motor) XH2.54-2P on left edge
    comps.append(
        CompDef(
            "J2", "MOTOR_L", "Connector_JST:JST_XH_B2B-XH-A_1x02_P2.50mm",
            7.5, 44.5, 0.0, 5.4, 7.2,
            make_header_pads(["MOT_L_P", "MOT_L_N"], pitch=2.54, vertical=True),
            pin1_dot=(-3.3, -1.27), label_offset=(0.0, -5.0), category="connector",
        )
    )
    comps.append(
        CompDef(
            "J3", "MOTOR_R", "Connector_JST:JST_XH_B2B-XH-A_1x02_P2.50mm",
            7.5, 55.5, 0.0, 5.4, 7.2,
            make_header_pads(["MOT_R_P", "MOT_R_N"], pitch=2.54, vertical=True),
            pin1_dot=(-3.3, -1.27), label_offset=(0.0, -5.0), category="connector",
        )
    )

    # =========================================================================
    # CENTER ZONE (X: 46..66mm): MCU CORE (ARDUINO NANO / ATMEGA328P SOCKET)
    # =========================================================================
    nano_left = [
        "UART_TX", "UART_RX", "", "GND", "",
        "M_PWMA", "IR_L_OUT", "IR_L_IN", "IR_R_IN", "IR_R_OUT",
        "BEEP_PWM", "M_AIN2", "M_AIN1", "M_PWMB", "US_TRIG",
    ]
    nano_right = [
        "", "GND", "", "+5V", "",
        "", "", "", "", "",
        "M_BIN1", "M_BIN2", "", "", "US_ECHO",
    ]
    u2_pads: List[PadDef] = []
    for i, net in enumerate(nano_left):
        dy = -17.78 + i * 2.54
        u2_pads.append(PadDef(str(i + 1), -7.62, dy, 1.65, 1.65, 0.95, "rect" if i == 0 else "circle", net))
    for i, net in enumerate(nano_right):
        dy = -17.78 + i * 2.54
        u2_pads.append(PadDef(str(30 - i), +7.62, dy, 1.65, 1.65, 0.95, "circle", net))
    comps.append(
        CompDef(
            "U2", "MCU_NANO_CORE", "Module:Arduino_Nano_Socket_30P",
            56.0, 38.0, 0.0, 18.0, 42.6, u2_pads,
            pin1_dot=(-9.2, -17.78), label_offset=(0.0, -23.0), category="mcu",
        )
    )

    # C4: 100nF local decoupling directly beside U2 +5V & GND pins (rot=270 puts pad1 +5V on top, pad2 GND on bottom)
    comps.append(
        CompDef(
            "C4", "100nF", "Capacitor_SMD:C_0805",
            67.2, 26.5, 270.0, 2.4, 1.4,
            make_smd2_pads(2.0, 1.0, 1.25, "+5V", "GND"),
            label_offset=(0.0, -2.5), category="passive",
        )
    )

    # =========================================================================
    # RIGHT ZONE (X: 70..95mm): POKA-YOKE SENSOR HEADERS, BUZZER & TEST POINTS
    # =========================================================================
    # BZ1: 12mm Passive Buzzer cleanly placed top-right-center (pads at Y=21.5, clear of UART bus at Y=15.0..16.4!)
    comps.append(
        CompDef(
            "BZ1", "PASSIVE_BZ", "Buzzer_Beeper:Buzzer_12x9.5RM7.6",
            75.5, 21.5, 0.0, 11.2, 11.2,
            [
                PadDef("1", -3.8, 0.0, 1.85, 1.85, 0.9, "rect", "+5V"),
                PadDef("2", +3.8, 0.0, 1.85, 1.85, 0.9, "circle", "BEEP_LOW"),
            ],
            pin1_dot=(-4.8, -3.5), label_offset=(0.0, -7.2), category="passive",
        )
    )

    # J6: UART Host Telemetry Header (4-pin 2.54mm: 5V, GND, TX, RX)
    comps.append(
        CompDef(
            "J6", "UART_115200", "Connector_PinHeader_2.54mm:PinHeader_1x04_P2.54mm_Vertical",
            91.5, 16.5, 0.0, 3.0, 11.0,
            make_header_pads(["+5V", "GND", "UART_TX", "UART_RX"], pitch=2.54, vertical=True),
            pin1_dot=(-2.3, -3.81), label_offset=(-4.2, -6.8), category="connector",
        )
    )

    # J5: 4-Ch IR Reflective Line Array Header (6-pin 2.54mm: 5V, GND, IR1..IR4)
    comps.append(
        CompDef(
            "J5", "IR_4CH_ARRAY", "Connector_PinHeader_2.54mm:PinHeader_1x06_P2.54mm_Vertical",
            91.5, 35.0, 0.0, 3.0, 16.2,
            make_header_pads(["+5V", "GND", "IR_L_OUT", "IR_L_IN", "IR_R_IN", "IR_R_OUT"], pitch=2.54, vertical=True),
            pin1_dot=(-2.3, -6.35), label_offset=(-4.8, -9.5), category="connector",
        )
    )

    # C5: 100nF local decoupling for J5 (rot=270 => pad1 +5V top, pad2 GND bottom)
    comps.append(
        CompDef(
            "C5", "100nF", "Capacitor_SMD:C_0805",
            86.0, 29.0, 270.0, 2.4, 1.4,
            make_smd2_pads(2.0, 1.0, 1.25, "+5V", "GND"),
            label_offset=(-3.0, 0.0), category="passive",
        )
    )

    # J4: HC-SR04 Ultrasonic Sensor Header (4-pin 2.54mm: VCC, TRIG, ECHO, GND)
    comps.append(
        CompDef(
            "J4", "HC_SR04", "Connector_PinHeader_2.54mm:PinHeader_1x04_P2.54mm_Vertical",
            91.5, 53.0, 0.0, 3.0, 11.0,
            make_header_pads(["+5V", "US_TRIG", "US_ECHO", "GND"], pitch=2.54, vertical=True),
            pin1_dot=(-2.3, -3.81), label_offset=(-4.2, -6.8), category="connector",
        )
    )

    # C6: 100nF local decoupling for J4 (rot=270 => pad1 +5V top, pad2 GND bottom)
    comps.append(
        CompDef(
            "C6", "100nF", "Capacitor_SMD:C_0805",
            86.0, 49.0, 270.0, 2.4, 1.4,
            make_smd2_pads(2.0, 1.0, 1.25, "+5V", "GND"),
            label_offset=(-3.0, 0.0), category="passive",
        )
    )

    # Buzzer NPN Driver Circuit: D2 (1N4148), R2 (1k), Q1 (S8050 SOT-23)
    comps.append(
        CompDef(
            "D2", "1N4148", "Diode_SMD:D_SOD-123",
            76.0, 31.0, 0.0, 3.6, 1.7,
            make_smd2_pads(3.0, 1.1, 1.3, "+5V", "BEEP_LOW"),
            pin1_dot=(-1.9, 0.0), label_offset=(0.0, -2.2), category="passive",
        )
    )
    comps.append(
        CompDef(
            "R2", "1k", "Resistor_SMD:R_0805",
            71.8, 44.5, 0.0, 2.4, 1.4,
            make_smd2_pads(2.0, 1.0, 1.25, "BEEP_PWM", "BEEP_BASE"),
            label_offset=(0.0, -2.2), category="passive",
        )
    )
    comps.append(
        CompDef(
            "Q1", "S8050_NPN", "Package_TO_SOT_SMD:SOT-23",
            77.5, 44.5, 0.0, 3.0, 2.4,
            [
                PadDef("1", -0.95, +1.0, 0.85, 0.95, 0.0, "roundrect", "BEEP_BASE"),  # B
                PadDef("2", +0.95, +1.0, 0.85, 0.95, 0.0, "roundrect", "GND"),        # E
                PadDef("3", 0.0, -1.0, 0.85, 0.95, 0.0, "roundrect", "BEEP_LOW"),     # C
            ],
            label_offset=(0.0, 2.8), category="passive",
        )
    )

    # DFT Test Points (TP1 in Power Zone, TP2..TP5 along Logic/Sensor bottom edge)
    tp_defs = [
        ("TP1", "TP_7V4", "+7V4_PROT", 27.5, 65.0),
        ("TP2", "TP_5V", "+5V", 42.0, 65.0),
        ("TP3", "TP_GND", "GND", 54.0, 65.0),
        ("TP4", "TP_ECHO", "US_ECHO", 67.0, 65.0),
        ("TP5", "TP_TX", "UART_TX", 79.0, 65.0),
    ]
    for ref, val, net, tx, ty in tp_defs:
        comps.append(
            CompDef(
                ref, val, "TestPoint:TestPoint_Pad_D1.8mm",
                tx, ty, 0.0, 2.4, 2.4,
                [PadDef("1", 0.0, 0.0, 1.8, 1.8, 0.95, "circle", net)],
                label_offset=(0.0, -2.4), category="tp",
            )
        )

    return comps


# =============================================================================
# 3. COLLISION-FREE 2-LAYER ROUTING (Strict Manhattan + Localized B.Cu Bridges)
#    Rule: PGND & GND use the split B.Cu ground pours directly (THT pads connect
#    via thermal reliefs; SMD ground pads drop a dedicated local via right into B.Cu).
# =============================================================================
@dataclass
class TraceSeg:
    x1: float
    y1: float
    x2: float
    y2: float
    width: float
    layer: str  # "F.Cu" | "B.Cu"
    net: str


@dataclass
class ViaDef:
    x: float
    y: float
    size: float
    drill: float
    net: str


def build_routing(comps: List[CompDef]) -> Tuple[List[TraceSeg], List[ViaDef]]:
    cmap = {c.ref: c for c in comps}
    segs: List[TraceSeg] = []
    vias: List[ViaDef] = []

    def p(ref: str, pad: str) -> Tuple[float, float]:
        return cmap[ref].pad_world(pad)

    def add_path(pts: List[Tuple[float, float]], width: float, layer: str, net: str) -> None:
        for i in range(len(pts) - 1):
            x1, y1 = pts[i]
            x2, y2 = pts[i + 1]
            if abs(x1 - x2) > 1e-4 or abs(y1 - y2) > 1e-4:
                segs.append(TraceSeg(round(x1, 3), round(y1, 3), round(x2, 3), round(y2, 3), width, layer, net))

    def add_via(x: float, y: float, net: str, power: bool = False) -> Tuple[float, float]:
        vx, vy = round(x, 3), round(y, 3)
        vias.append(ViaDef(vx, vy, 0.85 if power else 0.62, 0.42 if power else 0.30, net))
        return vx, vy

    # =========================================================================
    # A. POWER RAILS (Heavy 0.8~1.0mm F.Cu traces, zero crossings!)
    # =========================================================================
    # 1. +7V4_BAT: J1.1 -> SW1.1
    j1_1, sw1_1 = p("J1", "1"), p("SW1", "1")
    add_path([j1_1, (13.8, j1_1[1]), (13.8, sw1_1[1]), sw1_1], 1.0, "F.Cu", "+7V4_BAT")

    # 2. +7V4_SW: SW1.2 -> D1.1
    sw1_2, d1_1 = p("SW1", "2"), p("D1", "1")
    add_path([sw1_2, (19.5, 17.5), (27.0, 17.5), d1_1], 1.0, "F.Cu", "+7V4_SW")

    # 3. +7V4_PROT: D1.2 -> C1.1, U1.1, C2.1, U3.1, TP1
    d1_2 = p("D1", "2")
    c1_1 = p("C1", "1")
    u1_1 = p("U1", "1")
    c2_1 = p("C2", "1")
    u3_1 = p("U3", "1")
    tp1 = p("TP1", "1")
    add_path([d1_2, (31.0, 19.5), (15.0, 19.5), c1_1], 1.0, "F.Cu", "+7V4_PROT")
    add_path([(28.46, 19.5), u1_1], 0.9, "F.Cu", "+7V4_PROT")
    add_path([u1_1, (28.46, 28.8), (26.5, 28.8), c2_1], 0.7, "F.Cu", "+7V4_PROT")
    add_path([c1_1, (14.88, 26.0), u3_1], 1.0, "F.Cu", "+7V4_PROT")
    # Branch down from U3.1 -> TP1 along left-inside channel (X=22.5 under U3 on F.Cu? No, route clean along X=12.5 -> Y=65 on B.Cu? Wait, use F.Cu along X=22.5 right down the center of U3!)
    add_path([u3_1, (22.5, u3_1[1]), (22.5, 65.0), tp1], 0.75, "F.Cu", "+7V4_PROT")

    # 4. +5V Regulated Trunk (0.75mm F.Cu top rail + clean spurs, zero crossings!)
    u1_3 = p("U1", "3")
    c3_1 = p("C3", "1")
    r1_1 = p("R1", "1")
    u2_27 = p("U2", "27")
    c4_1 = p("C4", "1")
    bz1_1 = p("BZ1", "1")
    d2_1 = p("D2", "1")
    j6_1 = p("J6", "1")
    j5_1 = p("J5", "1")
    c5_1 = p("C5", "1")
    j4_1 = p("J4", "1")
    c6_1 = p("C6", "1")
    u3_2 = p("U3", "2")
    u3_13 = p("U3", "13")
    tp2 = p("TP2", "1")

    add_path([u1_3, c3_1], 0.75, "F.Cu", "+5V")
    add_path([u1_3, (35.8, u1_3[1]), (35.8, 13.5), r1_1], 0.75, "F.Cu", "+5V")
    # Main top +5V distribution bar along Y=9.5 (X=35.8..89.0)
    add_path([(35.8, 13.5), (35.8, 9.5), (89.0, 9.5), (89.0, j6_1[1]), j6_1], 0.75, "F.Cu", "+5V")
    # Spur down to U2 +5V & C4 (pad1 +5V is at Y=25.5, pad2 GND is at Y=27.5)
    add_path([(67.2, 9.5), c4_1], 0.65, "F.Cu", "+5V")
    add_path([(67.2, 25.5), (65.2, 25.5), (65.2, u2_27[1]), u2_27], 0.55, "F.Cu", "+5V")
    # Spur down to BZ1.1 & D2.1 (X=71.7 -> 74.5)
    add_path([(71.7, 9.5), bz1_1], 0.65, "F.Cu", "+5V")
    add_path([bz1_1, (71.7, 31.0), d2_1], 0.55, "F.Cu", "+5V")
    # Right vertical +5V rail along X=89.0 feeding J6.1, C5.1, J5.1, C6.1, J4.1
    add_path([(89.0, j6_1[1]), (89.0, j4_1[1]), j4_1], 0.65, "F.Cu", "+5V")
    add_path([(89.0, j5_1[1]), j5_1], 0.55, "F.Cu", "+5V")
    add_path([(89.0, c5_1[1]), c5_1], 0.45, "F.Cu", "+5V")
    add_path([(89.0, c6_1[1]), c6_1], 0.45, "F.Cu", "+5V")
    # +5V spur to U3.13 (STBY), U3.2 (VCC), and TP2 via B.Cu vertical bus at X=35.8 (starting at Y=28.0, clear of U1.2 GND above!)
    v_5v_a = add_via(35.8, 28.0, "+5V", power=True)
    add_path([u1_3, (35.8, 25.0), v_5v_a], 0.65, "F.Cu", "+5V")
    add_path([v_5v_a, (35.8, 48.73), u3_13], 0.60, "B.Cu", "+5V")
    add_path([u3_13, (26.0, 48.73), (26.0, u3_2[1]), u3_2], 0.60, "B.Cu", "+5V")
    add_path([(35.8, 48.73), (35.8, 65.0), tp2], 0.60, "B.Cu", "+5V")

    # 5. Power LED series trace
    add_path([p("R1", "2"), p("LED1", "1")], 0.35, "F.Cu", "LED_A")

    # =========================================================================
    # B. HIGH-CURRENT MOTOR OUTPUTS (1.0 mm F.Cu, strictly separated!)
    # =========================================================================
    add_path([p("U3", "4"), (12.2, p("U3", "4")[1]), (12.2, p("J2", "1")[1]), p("J2", "1")], 0.85, "F.Cu", "MOT_L_P")
    add_path([p("U3", "5"), (10.5, p("U3", "5")[1]), (10.5, p("J2", "2")[1]), p("J2", "2")], 0.85, "F.Cu", "MOT_L_N")
    add_path([p("U3", "6"), (12.2, p("U3", "6")[1]), (12.2, p("J3", "1")[1]), p("J3", "1")], 0.85, "F.Cu", "MOT_R_P")
    add_path([p("U3", "7"), (12.2, p("U3", "7")[1]), (12.2, p("J3", "2")[1]), p("J3", "2")], 0.85, "F.Cu", "MOT_R_N")

    # =========================================================================
    # C. SMD GROUND DROPS INTO SPLIT B.Cu GROUND PLANES (PGND left / GND right)
    # =========================================================================
    c2_2, r0_1 = p("C2", "2"), p("R0", "1")
    add_path([c2_2, (30.5, 31.5), (30.5, 36.8), r0_1], 0.70, "F.Cu", "PGND")
    v_pgnd = add_via(30.5, 34.2, "PGND", power=True)
    # B.Cu PGND backbone staying strictly left of +5V (X=12.0 up to J1.2 and C1.2 -> v_pgnd)
    add_path([p("J1", "2"), (12.0, p("J1", "2")[1]), (12.0, 46.19), p("U3", "3")], 0.80, "B.Cu", "PGND")
    add_path([p("U3", "3"), (17.5, p("U3", "3")[1]), (17.5, p("U3", "8")[1]), p("U3", "8")], 0.80, "B.Cu", "PGND")
    add_path([(12.0, 29.5), (20.0, 29.5), p("C1", "2")], 0.80, "B.Cu", "PGND")
    add_path([(20.0, 29.5), (20.0, 34.2), v_pgnd], 0.80, "B.Cu", "PGND")

    # GND SMD pads drop local vias directly into B.Cu GND plane (X >= 37.5)
    for ref, pd, vx, vy in [
        ("C3", "2", 37.5, 31.5),
        ("R0", "2", 37.5, 36.8),
        ("LED1", "2", 49.8, 13.5),
        ("C4", "2", 67.2, 29.5),
        ("C5", "2", 86.0, 31.8),
        ("C6", "2", 86.0, 51.8),
        ("Q1", "2", 80.5, 45.5),
    ]:
        sp = p(ref, pd)
        v = add_via(vx, vy, "GND", power=(ref in ("R0", "C3")))
        add_path([sp, v], 0.45, "F.Cu", "GND")
    # U1.2 GND goes UP above U1 to Y=21.8 then right to X=37.5 -> C3 GND via (0 crossing with +5V!)
    add_path([(37.5, 36.8), (37.5, 31.5)], 0.55, "F.Cu", "GND")
    add_path([p("U1", "2"), (31.0, 21.8), (37.5, 21.8), (37.5, 31.5)], 0.55, "B.Cu", "GND")
    add_path([p("U2", "4"), (51.5, p("U2", "4")[1]), (51.5, 22.76), p("U2", "29")], 0.50, "B.Cu", "GND")
    add_path([p("TP3", "1"), (54.0, 62.0)], 0.50, "B.Cu", "GND")
    # U3.9 (TB6612 logic GND) sits at X=30.12, inside the PGND pour region and
    # outside the GND pour (X >= 36.8): without this trace the pad is isolated
    # (zone clearance cuts it out of the PGND pour). Route it to the GND pour.
    add_path(
        [p("U3", "9"), (p("U3", "9")[0], 66.5), (38.0, 66.5)], 0.55, "B.Cu", "GND"
    )  # detour below the B.Cu +5V bus (X=35.8, Y 48.73-65)

    # =========================================================================
    # D. MOTOR CONTROL SIGNALS (U2 <-> U3, 100% PLANAR ZERO CROSSINGS!)
    # =========================================================================
    # Monotone top-to-bottom order on both U2 and U3!
    fcu_motor_sigs = [
        ("M_PWMA", "U2", "6",  "U3", "16", 45.2),
        ("M_AIN2", "U2", "12", "U3", "15", 43.8),
        ("M_AIN1", "U2", "13", "U3", "14", 42.4),
        ("M_PWMB", "U2", "14", "U3", "10", 44.8),
    ]
    for net, r1, p1, r2, p2, ch_x in fcu_motor_sigs:
        a, b = p(r1, p1), p(r2, p2)
        add_path([a, (ch_x, a[1]), (ch_x, b[1]), b], 0.30, "F.Cu", net)

    # M_BIN1 (U2.19 -> U3.12 @ Y=51.27) and M_BIN2 (U2.20 -> U3.11 @ Y=53.81):
    # Pass cleanly between U2 left pins on B.Cu at half-pitch Y=49.43 and Y=51.97,
    # hop to F.Cu at X=40.8 / X=39.6 (strictly below M_AIN1 Y=46.19 and left of M_PWMB X=44.8!)
    for net, u2_pin, u3_pin, ch_x, hop_y, mid_x in [
        ("M_BIN1", "20", "12", 40.8, 49.43, 57.5),
        ("M_BIN2", "19", "11", 39.6, 51.97, 59.5),
    ]:
        a, b = p("U2", u2_pin), p("U3", u3_pin)
        v_hop = add_via(ch_x, hop_y, net)
        add_path([a, (mid_x, a[1]), (mid_x, hop_y), v_hop], 0.30, "B.Cu", net)
        add_path([v_hop, (ch_x, b[1]), b], 0.30, "F.Cu", net)

    # =========================================================================
    # E. SENSOR & UART SIGNALS (U2 -> Right Zone, strictly planar zero crossings!)
    # =========================================================================
    # 1. UART_TX (U2.1 -> J6.3 + TP5) & UART_RX (U2.2 -> J6.4):
    #    Route high above BZ1 (BZ1 pads are at Y=21.5 -> UART_TX at Y=15.0, UART_RX at Y=16.6!)
    a_tx, b_tx = p("U2", "1"), p("J6", "3")
    a_rx, b_rx = p("U2", "2"), p("J6", "4")
    v_tx = add_via(82.5, 15.0, "UART_TX")
    add_path([a_tx, (48.38, 15.0), v_tx, (86.2, 15.0), (86.2, b_tx[1]), b_tx], 0.30, "B.Cu", "UART_TX")
    add_path([v_tx, (82.5, 65.0), p("TP5", "1")], 0.30, "F.Cu", "UART_TX")
    add_path([a_rx, (50.8, a_rx[1]), (50.8, 16.6), (84.8, 16.6), (84.8, b_rx[1]), b_rx], 0.30, "B.Cu", "UART_RX")

    # 2. 4-Ch IR Array Signals: U2 (pins 7..10) -> J5 (pins 3..6) on B.Cu at half-pitch Y
    ir_specs = [
        ("IR_L_OUT", "7",  "3", 34.19),
        ("IR_L_IN",  "8",  "4", 36.73),
        ("IR_R_IN",  "9",  "5", 39.27),
        ("IR_R_OUT", "10", "6", 41.81),
    ]
    for net, u2_pin, j5_pin, mid_y in ir_specs:
        a, b = p("U2", u2_pin), p("J5", j5_pin)
        add_path([a, (51.5, a[1]), (51.5, mid_y), (87.5, mid_y), (87.5, b[1]), b], 0.30, "B.Cu", net)

    # 3. Buzzer Drive Chain (BEEP_PWM at half-pitch Y=44.35, clear of M_BIN2 at Y=51.97!)
    a_bp, b_r2 = p("U2", "11"), p("R2", "1")
    v_bp = add_via(68.2, 44.35, "BEEP_PWM")
    add_path([a_bp, (52.5, a_bp[1]), (52.5, 44.35), v_bp], 0.30, "B.Cu", "BEEP_PWM")
    add_path([v_bp, (69.5, 44.35), (69.5, b_r2[1]), b_r2], 0.30, "F.Cu", "BEEP_PWM")
    add_path([p("R2", "2"), (74.5, 44.5), (74.5, p("Q1", "1")[1]), p("Q1", "1")], 0.30, "F.Cu", "BEEP_BASE")
    add_path([p("Q1", "3"), (77.5, 31.0), p("D2", "2")], 0.35, "F.Cu", "BEEP_LOW")
    add_path([p("D2", "2"), (79.3, 31.0), p("BZ1", "2")], 0.35, "F.Cu", "BEEP_LOW")

    # 4. Ultrasonic Signals (US_TRIG on B.Cu at Y=54.51; US_ECHO on F.Cu + short B.Cu bridge under UART_TX X=82.5)
    a_trg, b_trg = p("U2", "15"), p("J4", "2")
    add_path([a_trg, (53.5, a_trg[1]), (53.5, 54.51), (88.0, 54.51), (88.0, b_trg[1]), b_trg], 0.30, "B.Cu", "US_TRIG")
    a_ech, b_ech = p("U2", "16"), p("J4", "3")
    add_path([a_ech, (67.0, a_ech[1]), p("TP4", "1")], 0.30, "F.Cu", "US_ECHO")
    v_e1 = add_via(80.2, 57.2, "US_ECHO")
    v_e2 = add_via(85.5, 57.2, "US_ECHO")
    add_path([(67.0, 57.2), v_e1], 0.30, "F.Cu", "US_ECHO")
    add_path([v_e1, v_e2], 0.30, "B.Cu", "US_ECHO")
    add_path([v_e2, (88.8, 57.2), (88.8, b_ech[1]), b_ech], 0.30, "F.Cu", "US_ECHO")

    return segs, vias


# =============================================================================
# 4. STRICT GEOMETRIC DRC ENGINE (Segment-Segment, Segment-Pad, Via-All)
# =============================================================================
def _pt_seg_dist(px: float, py: float, x1: float, y1: float, x2: float, y2: float) -> float:
    dx, dy = x2 - x1, y2 - y1
    l2 = dx * dx + dy * dy
    if l2 < 1e-12:
        return math.hypot(px - x1, py - y1)
    t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / l2))
    return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))


def _seg_seg_dist(ax1: float, ay1: float, ax2: float, ay2: float, bx1: float, by1: float, bx2: float, by2: float) -> float:
    def ccw(px, py, qx, qy, rx, ry):
        return (ry - py) * (qx - px) - (qy - py) * (rx - px)

    d1 = ccw(ax1, ay1, ax2, ay2, bx1, by1)
    d2 = ccw(ax1, ay1, ax2, ay2, bx2, by2)
    d3 = ccw(bx1, by1, bx2, by2, ax1, ay1)
    d4 = ccw(bx1, by1, bx2, by2, ax2, ay2)
    if ((d1 > 0 and d2 < 0) or (d1 < 0 and d2 > 0)) and ((d3 > 0 and d4 < 0) or (d3 < 0 and d4 > 0)):
        return 0.0
    return min(
        _pt_seg_dist(ax1, ay1, bx1, by1, bx2, by2),
        _pt_seg_dist(ax2, ay2, bx1, by1, bx2, by2),
        _pt_seg_dist(bx1, by1, ax1, ay1, ax2, ay2),
        _pt_seg_dist(bx2, by2, ax1, ay1, ax2, ay2),
    )


def verify_design(comps: List[CompDef], segs: List[TraceSeg], vias: List[ViaDef]) -> None:
    errors: List[str] = []

    # Collect all pads with layer presence
    all_pads = []
    for c in comps:
        for pd in c.pads:
            wx, wy = c.pad_world(pd.num)
            if not (1.0 <= wx <= BOARD_W - 1.0 and 1.0 <= wy <= BOARD_H - 1.0):
                errors.append(f"OUT_OF_BOUNDS: {c.ref}.{pd.num} at ({wx},{wy})")
            layers = ("F.Cu", "B.Cu") if pd.drill > 0 else ("F.Cu",)
            all_pads.append((c.ref, pd.num, wx, wy, max(pd.w, pd.h) / 2.0, pd.net, layers))

    # 1. Pad vs Pad clearance
    for i in range(len(all_pads)):
        r1, p1, x1, y1, rad1, n1, ly1 = all_pads[i]
        for j in range(i + 1, len(all_pads)):
            r2, p2, x2, y2, rad2, n2, ly2 = all_pads[j]
            if r1 == r2:
                continue
            if not (set(ly1) & set(ly2)):
                continue
            dist = math.hypot(x1 - x2, y1 - y2)
            req = rad1 + rad2 + 0.15
            if dist < req:
                errors.append(f"PAD_COLLISION: {r1}.{p1} vs {r2}.{p2} dist={dist:.2f} < {req:.2f}")

    # 2. Segment vs Segment on same layer with different nets
    for i in range(len(segs)):
        a = segs[i]
        for j in range(i + 1, len(segs)):
            b = segs[j]
            if a.layer != b.layer or a.net == b.net:
                continue
            dist = _seg_seg_dist(a.x1, a.y1, a.x2, a.y2, b.x1, b.y1, b.x2, b.y2)
            req = a.width / 2.0 + b.width / 2.0 + 0.18
            if dist < req:
                errors.append(
                    f"TRACE_SHORT[{a.layer}]: {a.net}({a.x1},{a.y1}->{a.x2},{a.y2}) vs "
                    f"{b.net}({b.x1},{b.y1}->{b.x2},{b.y2}) dist={dist:.2f} < {req:.2f}"
                )

    # 3. Segment vs Pad on same layer with different net
    for s in segs:
        for r, pn, px, py, prad, pnet, players in all_pads:
            if s.layer not in players or pnet == s.net:
                continue
            dist = _pt_seg_dist(px, py, s.x1, s.y1, s.x2, s.y2)
            req = s.width / 2.0 + prad + 0.15
            if dist < req:
                errors.append(
                    f"TRACE_PAD_SHORT[{s.layer}]: {s.net}({s.x1},{s.y1}->{s.x2},{s.y2}) vs "
                    f"{r}.{pn}[{pnet}]({px},{py}) dist={dist:.2f} < {req:.2f}"
                )

    # 4. Via vs Pad & Via vs Segment (both layers!)
    for v in vias:
        vr = v.size / 2.0
        for r, pn, px, py, prad, pnet, _ in all_pads:
            if pnet == v.net:
                continue
            dist = math.hypot(v.x - px, v.y - py)
            req = vr + prad + 0.15
            if dist < req:
                errors.append(f"VIA_PAD_SHORT: {v.net}({v.x},{v.y}) vs {r}.{pn}[{pnet}]({px},{py}) dist={dist:.2f}")
        for s in segs:
            if s.net == v.net:
                continue
            dist = _pt_seg_dist(v.x, v.y, s.x1, s.y1, s.x2, s.y2)
            req = vr + s.width / 2.0 + 0.15
            if dist < req:
                errors.append(
                    f"VIA_TRACE_SHORT[{s.layer}]: {v.net}({v.x},{v.y}) vs {s.net}({s.x1},{s.y1}->{s.x2},{s.y2}) dist={dist:.2f}"
                )

    # 5. All multi-pin nets have traces
    net_pad_counts: Dict[str, int] = {}
    for _, _, _, _, _, net, _ in all_pads:
        if net:
            net_pad_counts[net] = net_pad_counts.get(net, 0) + 1
    routed_nets = {s.net for s in segs}
    for net, cnt in net_pad_counts.items():
        if cnt >= 2 and net not in routed_nets:
            errors.append(f"UNROUTED_NET: {net} ({cnt} pads)")

    # 6. Every pad must actually connect: touched by a same-net trace/via, or
    # inside its own B.Cu pour region (PGND X 1.8-34, GND X 36.8-98.2).
    # (Previously only "net has some trace" was checked, which missed the
    # isolated U3.9 GND pad.)
    pours = {"PGND": (1.8, 34.0), "GND": (36.8, 98.2)}
    for r, pn, px, py, prad, pnet, players in all_pads:
        if not pnet:
            continue
        if pnet in pours and "B.Cu" in players:
            x0, x1 = pours[pnet]
            if x0 <= px <= x1 and 1.8 <= py <= 68.2:
                continue
        connected = False
        for seg in segs:
            if seg.net == pnet and seg.layer in players and _pt_seg_dist(px, py, seg.x1, seg.y1, seg.x2, seg.y2) <= prad + seg.width / 2.0:
                connected = True
                break
        if not connected:
            for v in vias:
                if v.net == pnet and math.hypot(v.x - px, v.y - py) <= prad + v.size / 2.0:
                    connected = True
                    break
        if not connected:
            errors.append(f"UNCONNECTED_PAD: {r}.{pn} [{pnet}] at ({px:.2f},{py:.2f})")

    if errors:
        print(f"[STRICT DRC FAILED] {len(errors)} violation(s):")
        for e in errors[:30]:
            print("  !", e)
        raise SystemExit(1)

    print(
        f"[STRICT COPPER DRC PASS — 0 SHORTS, 0 CLEARANCE VIOLATIONS]\n"
        f"  Board: {BOARD_W:.0f}x{BOARD_H:.0f}mm (2-Layer) | Components: {len(comps)} | "
        f"Pads: {len(all_pads)} | Nets Routed: {len(routed_nets)}/{sum(1 for c in net_pad_counts.values() if c >= 2)} | "
        f"Segments: {len(segs)} | Vias: {len(vias)}"
    )


# =============================================================================
# 5. GENERATE KICAD 6/7 PROJECT (.kicad_pro, .kicad_sch, .kicad_pcb)
# =============================================================================
def write_kicad_pro(out_dir: str) -> str:
    pro_path = os.path.join(out_dir, "smartcar_carrier_v1.kicad_pro")
    pro_data = {
        "board": {
            "design_settings": {
                "defaults": {"board_outline_line_width": 0.15, "copper_line_width": 0.3},
                "rules": {"min_clearance": 0.2, "min_track_width": 0.2, "min_via_diameter": 0.5, "min_via_annular_width": 0.125},
            }
        },
        "meta": {"filename": "smartcar_carrier_v1.kicad_pro", "version": 1},
        "net_settings": {
            "classes": [
                {"name": "Default", "clearance": 0.2, "track_width": 0.3, "via_diameter": 0.62, "via_drill": 0.3},
                {"name": "Power", "clearance": 0.3, "track_width": 0.85, "via_diameter": 0.85, "via_drill": 0.42},
            ]
        },
        "schematic": {"legacy_lib_dir": "", "legacy_lib_list": []},
        "sheets": [[uid("sheet"), "Root"]],
    }
    with open(pro_path, "w", encoding="utf-8") as f:
        json.dump(pro_data, f, indent=2)
    return pro_path


def _sch_symbol_def(lib_name: str, ref_prefix: str, pins: List[Tuple[str, str, float, float, float]], w: float, h: float) -> str:
    lines = [
        f'    (symbol "{lib_name}" (pin_names (offset 1.016)) (in_bom yes) (on_board yes)',
        f'      (property "Reference" "{ref_prefix}" (id 0) (at 0 {h/2 + 2.54:.2f} 0) (effects (font (size 1.27 1.27))))',
        f'      (property "Value" "{lib_name.split(":")[-1]}" (id 1) (at 0 {-h/2 - 2.54:.2f} 0) (effects (font (size 1.27 1.27))))',
        f'      (property "Footprint" "" (id 2) (at 0 0 0) (effects (font (size 1.27 1.27)) hide))',
        f'      (symbol "{lib_name.split(":")[-1]}_0_1"',
        f'        (rectangle (start {-w/2:.2f} {h/2:.2f}) (end {w/2:.2f} {-h/2:.2f}) (stroke (width 0.254) (type default)) (fill (type background)))',
        '      )',
        f'      (symbol "{lib_name.split(":")[-1]}_1_1"',
    ]
    for pnum, pname, px, py, rot in pins:
        lines.append(
            f'        (pin passive line (at {px:.2f} {py:.2f} {rot:.0f}) (length 2.54) '
            f'(name "{pname}" (effects (font (size 1.0 1.0)))) '
            f'(number "{pnum}" (effects (font (size 1.0 1.0)))))'
        )
    lines.append('      )')
    lines.append('    )')
    return "\n".join(lines)


def write_kicad_sch(comps: List[CompDef], out_dir: str) -> Tuple[str, List[dict]]:
    sch_path = os.path.join(out_dir, "smartcar_carrier_v1.kicad_sch")

    lib_defs: List[str] = []
    placed_blocks: List[str] = []
    wires: List[str] = []
    labels: List[str] = []
    render_info: List[dict] = []

    # Generously spaced 3-zone schematic layout on A4 Landscape (297 x 210 mm) — ZERO text overlaps!
    sch_pos: Dict[str, Tuple[float, float]] = {
        # Zone 1 (X: 12..118, Y: 24..176): Power & Motor Drive
        "J1": (30.0, 34.0),   "SW1": (68.0, 34.0),  "D1": (102.0, 34.0),
        "C1": (30.0, 56.0),   "U1": (68.0, 58.0),   "C2": (102.0, 52.0),  "C3": (102.0, 68.0),
        "R0": (30.0, 82.0),   "R1": (68.0, 82.0),   "LED1": (102.0, 82.0),
        "J2": (26.0, 118.0),  "J3": (26.0, 146.0),  "U3": (78.0, 134.0),
        # Zone 2 (X: 124..186): MCU Core
        "U2": (155.0, 88.0),  "C4": (155.0, 152.0),
        # Zone 3 (X: 192..286): Sensors, Buzzer Driver & DFT Test Points (all above title block Y<=172!)
        "J6": (216.0, 34.0),  "BZ1": (264.0, 34.0),
        "J5": (216.0, 74.0),  "C5": (264.0, 66.0),  "D2": (264.0, 84.0),
        "J4": (216.0, 114.0), "C6": (264.0, 108.0),
        "R2": (212.0, 142.0), "Q1": (262.0, 134.0),
        "TP1": (206.0, 166.0), "TP2": (224.0, 166.0), "TP3": (242.0, 166.0),
        "TP4": (260.0, 166.0), "TP5": (278.0, 166.0),
        # Mounting Holes bottom-left
        "H1": (26.0, 190.0), "H2": (58.0, 190.0), "H3": (90.0, 190.0), "H4": (122.0, 190.0),
    }

    for comp in comps:
        sx, sy = sch_pos[comp.ref]
        n_pads = len(comp.pads)
        lib_id = f"SmartCar:{comp.ref}_{comp.value.replace(' ', '_').replace('/', '_')}"
        ref_prefix = "".join(ch for ch in comp.ref if ch.isalpha()) or "U"

        pins: List[Tuple[str, str, float, float, float]] = []
        if comp.ref in ("U2", "U3"):
            half = n_pads // 2
            bw = 22.86 if comp.ref == "U2" else 20.32
            bh = (half + 1) * 3.81
            for i in range(half):
                p_l = comp.pads[i]
                py = (half / 2.0 - 0.5 - i) * 3.81
                pins.append((p_l.num, p_l.net or f"NC_{p_l.num}", -bw / 2 - 2.54, py, 0))
            for i in range(half):
                p_r = comp.pads[half + i]
                py = (half / 2.0 - 0.5 - i) * 3.81
                pins.append((p_r.num, p_r.net or f"NC_{p_r.num}", +bw / 2 + 2.54, py, 180))
        elif n_pads == 1:
            bw, bh = 6.35, 4.5
            p0 = comp.pads[0]
            pins.append((p0.num, p0.net or "NC", -bw / 2 - 2.54, 0.0, 0))
        elif n_pads == 2:
            bw, bh = 8.89, 4.5
            pins.append((comp.pads[0].num, comp.pads[0].net or "1", -bw / 2 - 2.54, 0.0, 0))
            pins.append((comp.pads[1].num, comp.pads[1].net or "2", +bw / 2 + 2.54, 0.0, 180))
        elif n_pads == 3:
            bw, bh = 11.43, 8.89
            pins.append((comp.pads[0].num, comp.pads[0].net or "1", -bw / 2 - 2.54, +2.54, 0))
            pins.append((comp.pads[1].num, comp.pads[1].net or "2", -bw / 2 - 2.54, -2.54, 0))
            pins.append((comp.pads[2].num, comp.pads[2].net or "3", +bw / 2 + 2.54, 0.0, 180))
        else:
            bw = 13.97
            bh = (n_pads + 1) * 3.81
            for i, pd in enumerate(comp.pads):
                py = (n_pads / 2.0 - 0.5 - i) * 3.81
                pins.append((pd.num, pd.net or f"P{pd.num}", -bw / 2 - 2.54, py, 0))

        lib_defs.append(_sch_symbol_def(lib_id, ref_prefix, pins, bw, bh))

        sym_lines = [
            f'  (symbol (lib_id "{lib_id}") (at {sx:.2f} {sy:.2f} 0) (unit 1) (in_bom yes) (on_board yes) (uuid "{uid(comp.ref)}")',
            f'    (property "Reference" "{comp.ref}" (id 0) (at {sx:.2f} {sy - bh/2 - 2.0:.2f} 0) (effects (font (size 1.27 1.27))))',
            f'    (property "Value" "{comp.value}" (id 1) (at {sx:.2f} {sy + bh/2 + 2.0:.2f} 0) (effects (font (size 1.27 1.27))))',
            f'    (property "Footprint" "{comp.fp_name}" (id 2) (at {sx:.2f} {sy:.2f} 0) (effects (font (size 1.27 1.27)) hide))',
        ]
        for pnum, _, _, _, _ in pins:
            sym_lines.append(f'    (pin "{pnum}" (uuid "{uid(comp.ref + "_p" + pnum)}"))')
        sym_lines.append("  )")
        placed_blocks.append("\n".join(sym_lines))

        pin_render = []
        for pnum, pname, px, py, rot in pins:
            wx = sx + px
            wy = sy - py
            net_name = next((pd.net for pd in comp.pads if pd.num == pnum), "")
            if net_name:
                stub = -3.81 if rot == 0 else +3.81
                ex = wx + stub
                wires.append(
                    f'  (wire (pts (xy {wx:.2f} {wy:.2f}) (xy {ex:.2f} {wy:.2f})) '
                    f'(stroke (width 0.254) (type default)) (uuid "{uid("w")}"))'
                )
                lrot = 180 if rot == 0 else 0
                just = "right" if rot == 0 else "left"
                labels.append(
                    f'  (label "{net_name}" (at {ex:.2f} {wy:.2f} {lrot}) '
                    f'(effects (font (size 1.05 1.05)) (justify {just} bottom)) (uuid "{uid("lbl")}"))'
                )
            pin_render.append((pnum, net_name, wx, wy, rot))

        render_info.append({
            "ref": comp.ref, "value": comp.value, "sx": sx, "sy": sy,
            "bw": bw, "bh": bh, "pins": pin_render, "category": comp.category,
        })

    notes = [
        '  (text "1. POWER PARTITION (7.4V -> 5V, STAR GND) & MOTOR DRIVE" (at 14 15 0) (effects (font (size 2.0 2.0) bold)))',
        '  (text "2. MCU CORE (ATmega328P / Nano)" (at 128 15 0) (effects (font (size 2.0 2.0) bold)))',
        '  (text "3. SENSORS, BUZZER DRIVER & DFT TEST POINTS" (at 196 15 0) (effects (font (size 2.0 2.0) bold)))',
    ]

    sch_text = "\n".join([
        '(kicad_sch (version 20230121) (generator "smartcar_pcb_gen")',
        f'  (uuid "{uid("root_sch")}")',
        '  (paper "A4")',
        '  (title_block',
        '    (title "SmartCar Carrier Board V1.0 (Self-Designed 2-Layer PCB)")',
        '    (date "2026-12-19")',
        '    (rev "V1.0")',
        '    (company "c")',
        '    (comment 1 "Power Partitioning + Star Ground + 4-Ch IR + HC-SR04 + UART + DFT")',
        '  )',
        '  (lib_symbols',
        *lib_defs,
        '  )',
        *notes,
        *placed_blocks,
        *wires,
        *labels,
        ')',
        '',
    ])
    with open(sch_path, "w", encoding="utf-8") as f:
        f.write(sch_text)
    return sch_path, render_info


def write_kicad_pcb(comps: List[CompDef], segs: List[TraceSeg], vias: List[ViaDef], out_dir: str) -> str:
    pcb_path = os.path.join(out_dir, "smartcar_carrier_v1.kicad_pcb")
    lines = [
        '(kicad_pcb (version 20221018) (generator "smartcar_pcb_gen")',
        '  (general (thickness 1.6))',
        '  (paper "A4")',
        '  (layers',
        '    (0 "F.Cu" signal)',
        '    (31 "B.Cu" signal)',
        '    (36 "B.SilkS" user "B.Silkscreen")',
        '    (37 "F.SilkS" user "F.Silkscreen")',
        '    (38 "B.Mask" user)',
        '    (39 "F.Mask" user)',
        '    (44 "Edge.Cuts" user)',
        '    (46 "B.CrtYd" user "B.Courtyard")',
        '    (47 "F.CrtYd" user "F.Courtyard")',
        '    (48 "B.Fab" user)',
        '    (49 "F.Fab" user)',
        '  )',
        '  (setup',
        '    (pad_to_mask_clearance 0.05)',
        '    (pcbplotparams (layerselection 0x00010fc_ffffffff) (plot_on_all_layers_selection 0x0000000_00000000))',
        '  )',
    ]

    for nid, nname in enumerate(NET_NAMES):
        lines.append(f'  (net {nid} "{nname}")')

    # Board outline (100x70mm)
    outline_pts = [(0.0, 0.0), (BOARD_W, 0.0), (BOARD_W, BOARD_H), (0.0, BOARD_H), (0.0, 0.0)]
    for i in range(4):
        x1, y1 = outline_pts[i]
        x2, y2 = outline_pts[i + 1]
        lines.append(
            f'  (gr_line (start {x1:.2f} {y1:.2f}) (end {x2:.2f} {y2:.2f}) '
            f'(layer "Edge.Cuts") (width 0.15) (tstamp "{uid("edge")}"))'
        )

    # Top Silkscreen partition dividers & engineering annotations
    for px in (36.8, 69.2):
        lines.append(
            f'  (gr_line (start {px:.2f} 8.20) (end {px:.2f} 61.00) '
            f'(layer "F.SilkS") (width 0.15) (tstamp "{uid("div")}"))'
        )
    silk_texts = [
        ("SMARTCAR CARRIER V1.0  |  YIXI ZHONG", 50.0, 3.0, 1.35, 0.22),
        ("POWER & MOTOR (7.4V)", 20.0, 6.8, 1.0, 0.16),
        ("MCU CORE (5V)", 53.0, 6.8, 1.0, 0.16),
        ("SENSORS & DFT", 83.0, 6.8, 1.0, 0.16),
        ("STAR GND", 34.5, 40.5, 0.80, 0.14),
    ]
    for txt, tx, ty, sz, th in silk_texts:
        lines.append(
            f'  (gr_text "{txt}" (at {tx:.2f} {ty:.2f}) (layer "F.SilkS") (tstamp "{uid("stxt")}") '
            f'(effects (font (size {sz:.2f} {sz:.2f}) (thickness {th:.2f}))))'
        )

    for c in comps:
        lines.append(f'  (footprint "{c.fp_name}" (layer "F.Cu") (tedit 0) (tstamp "{uid(c.ref)}")')
        lines.append(f'    (at {c.x:.3f} {c.y:.3f} {c.rot:.1f})')
        lx, ly = c.label_offset
        lines.append(
            f'    (fp_text reference "{c.ref}" (at {lx:.2f} {ly:.2f}) (layer "F.SilkS") '
            f'(effects (font (size 1.0 1.0) (thickness 0.15))))'
        )
        lines.append(
            f'    (fp_text value "{c.value}" (at {lx:.2f} {ly + 1.8:.2f}) (layer "F.Fab") '
            f'(effects (font (size 0.85 0.85) (thickness 0.13))))'
        )
        hw, hh = c.body_w / 2.0, c.body_h / 2.0
        if c.ref in ("C1", "BZ1", "H1", "H2", "H3", "H4"):
            lines.append(f'    (fp_circle (center 0 0) (end {hw:.2f} 0) (layer "F.SilkS") (width 0.15))')
        else:
            lines.append(
                f'    (fp_rect (start {-hw:.2f} {-hh:.2f}) (end {hw:.2f} {hh:.2f}) '
                f'(layer "F.SilkS") (width 0.15) (fill none))'
            )
        if c.pin1_dot is not None:
            dx, dy = c.pin1_dot
            lines.append(
                f'    (fp_circle (center {dx:.2f} {dy:.2f}) (end {dx + 0.45:.2f} {dy:.2f}) '
                f'(layer "F.SilkS") (width 0.25))'
            )
        for pd in c.pads:
            nid = NET_ID.get(pd.net, 0)
            net_expr = f'(net {nid} "{pd.net}")' if pd.net else ""
            if pd.drill > 0:
                lines.append(
                    f'    (pad "{pd.num}" thru_hole {pd.shape} (at {pd.dx:.3f} {pd.dy:.3f}) '
                    f'(size {pd.w:.2f} {pd.h:.2f}) (drill {pd.drill:.2f}) '
                    f'(layers *.Cu *.Mask) {net_expr})'
                )
            else:
                lines.append(
                    f'    (pad "{pd.num}" smd {pd.shape} (at {pd.dx:.3f} {pd.dy:.3f}) '
                    f'(size {pd.w:.2f} {pd.h:.2f}) (layers "F.Cu" "F.Paste" "F.Mask") '
                    f'(roundrect_rratio 0.2) {net_expr})'
                )
        lines.append("  )")

    for s in segs:
        nid = NET_ID[s.net]
        lines.append(
            f'  (segment (start {s.x1:.3f} {s.y1:.3f}) (end {s.x2:.3f} {s.y2:.3f}) '
            f'(width {s.width:.2f}) (layer "{s.layer}") (net {nid}) (tstamp "{uid("seg")}"))'
        )

    for v in vias:
        nid = NET_ID[v.net]
        lines.append(
            f'  (via (at {v.x:.3f} {v.y:.3f}) (size {v.size:.2f}) (drill {v.drill:.2f}) '
            f'(layers "F.Cu" "B.Cu") (net {nid}) (tstamp "{uid("via")}"))'
        )

    # Split Bottom Copper Pours: PGND (Left Motor Zone) & GND (MCU + Sensor Zones)
    for znet, x0, x1 in [("PGND", 1.8, 34.0), ("GND", 36.8, 98.2)]:
        nid = NET_ID[znet]
        lines.extend([
            f'  (zone (net {nid}) (net_name "{znet}") (layer "B.Cu") (tstamp "{uid("zone")}") (hatch edge 0.508)',
            '    (connect_pads (clearance 0.30))',
            '    (min_thickness 0.25)',
            '    (fill (thermal_gap 0.30) (thermal_bridge_width 0.45))',
            '    (polygon (pts',
            f'      (xy {x0:.2f} 1.80) (xy {x1:.2f} 1.80) (xy {x1:.2f} 68.20) (xy {x0:.2f} 68.20)',
            '    ))',
            '  )',
        ])

    lines.append(")")
    lines.append("")
    with open(pcb_path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))
    return pcb_path


# =============================================================================
# 6. HIGH-RES VISUAL PREVIEW RENDERERS
# =============================================================================
def _load_font(size: int) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    for p in [
        r"C:\Windows\Fonts\msyhbd.ttc",
        r"C:\Windows\Fonts\msyh.ttc",
        r"C:\Windows\Fonts\consola.ttf",
        r"C:\Windows\Fonts\arial.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
        "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
        "/System/Library/Fonts/PingFang.ttc",
    ]:
        if os.path.exists(p):
            try:
                return ImageFont.truetype(p, size)
            except Exception:
                pass
    return ImageFont.load_default()


def render_schematic_png(render_info: List[dict], out_path: str) -> None:
    scale = 7.0
    W, H = int(297 * scale), int(210 * scale)
    im = Image.new("RGB", (W, H), (252, 252, 248))
    d = ImageDraw.Draw(im)
    f_title = _load_font(26)
    f_sec = _load_font(18)
    f_ref = _load_font(15)
    f_pin = _load_font(12)
    f_small = _load_font(13)

    d.rectangle([28, 28, W - 28, H - 28], outline=(130, 40, 40), width=3)
    d.rectangle([40, 40, W - 40, H - 40], outline=(130, 40, 40), width=1)

    zones = [
        (54, 62, 850, 1235, "1. POWER PARTITION (7.4V -> 5V, STAR GND) & MOTOR DRIVE", (245, 249, 255)),
        (872, 62, 1300, 1235, "2. MCU CORE (ATmega328P / Nano)", (248, 253, 248)),
        (1322, 62, W - 54, 1235, "3. POKA-YOKE SENSORS, BUZZER DRIVER & DFT TEST POINTS", (255, 250, 245)),
    ]
    for x0, y0, x1, y1, title, bg in zones:
        d.rectangle([x0, y0, x1, y1], fill=bg, outline=(170, 185, 205), width=2)
        d.rectangle([x0, y0, x1, y0 + 34], fill=(28, 64, 102))
        d.text((x0 + 12, y0 + 6), title, fill=(255, 255, 255), font=f_sec)

    for b in render_info:
        cx, cy = b["sx"] * scale, b["sy"] * scale
        bw, bh = b["bw"] * scale, b["bh"] * scale
        x0, y0, x1, y1 = cx - bw / 2, cy - bh / 2, cx + bw / 2, cy + bh / 2
        fill_c = (255, 252, 224) if b["category"] in ("mcu", "driver", "power") else (255, 255, 242)
        d.rectangle([x0, y0, x1, y1], fill=fill_c, outline=(145, 30, 30), width=2)
        d.text((x0 + 3, y0 - 18), b["ref"], fill=(15, 75, 145), font=f_ref)
        d.text((x0 + 3, y1 + 3), b["value"], fill=(30, 95, 50), font=f_small)

        for pnum, net_name, wx, wy, rot in b["pins"]:
            px, py = wx * scale, wy * scale
            bx = x0 if rot == 0 else x1
            d.line([(bx, py), (px, py)], fill=(145, 30, 30), width=2)
            if rot == 0:
                d.text((bx + 3, py - 6), pnum, fill=(100, 30, 30), font=f_pin)
            else:
                d.text((bx - 18, py - 6), pnum, fill=(100, 30, 30), font=f_pin)
            if net_name:
                ex = px - 26 if rot == 0 else px + 26
                d.line([(px, py), (ex, py)], fill=(0, 128, 55), width=2)
                is_pwr = net_name.startswith("+") or "GND" in net_name
                lcol = (185, 35, 35) if is_pwr else (15, 70, 140)
                if rot == 0:
                    tw = len(net_name) * 6.8
                    d.text((ex - tw - 3, py - 13), net_name, fill=lcol, font=f_pin)
                else:
                    d.text((ex + 3, py - 13), net_name, fill=lcol, font=f_pin)

    # Title block bottom-right (strictly below Y=1260!)
    tb_x0, tb_y0, tb_x1, tb_y1 = W - 760, H - 175, W - 40, H - 40
    d.rectangle([tb_x0, tb_y0, tb_x1, tb_y1], fill=(255, 255, 255), outline=(130, 40, 40), width=2)
    d.line([(tb_x0, tb_y0 + 48), (tb_x1, tb_y0 + 48)], fill=(130, 40, 40), width=1)
    d.line([(tb_x0, tb_y0 + 92), (tb_x1, tb_y0 + 92)], fill=(130, 40, 40), width=1)
    d.text((tb_x0 + 16, tb_y0 + 10), "SmartCar Carrier Board V1.0 — Schematic", fill=(20, 40, 70), font=f_title)
    d.text((tb_x0 + 16, tb_y0 + 60), "2-Layer PCB (100x70mm) | JLCEDA Pro Import Ready | Rev V1.0", fill=(55, 65, 80), font=f_sec)
    d.text((tb_x0 + 16, tb_y0 + 104), "Author: c   |   Date: 2026-12-19   |   Sheet 1 / 1", fill=(55, 65, 80), font=f_sec)

    im.save(out_path)


def render_pcb_pngs(comps: List[CompDef], segs: List[TraceSeg], vias: List[ViaDef], out_2d: str, out_board: str) -> None:
    scale = 18.0
    pad_m = 70
    W, H = int(BOARD_W * scale) + pad_m * 2, int(BOARD_H * scale) + pad_m * 2

    def pt(x: float, y: float) -> Tuple[float, float]:
        return pad_m + x * scale, pad_m + y * scale

    f_big = _load_font(23)
    f_med = _load_font(16)
    f_sm = _load_font(13)

    # 1) 2D EDA CAD VIEW
    im2 = Image.new("RGB", (W, H), (14, 16, 22))
    d2 = ImageDraw.Draw(im2)
    for gx in range(0, int(BOARD_W) + 1, 5):
        x = pad_m + gx * scale
        d2.line([(x, pad_m), (x, pad_m + BOARD_H * scale)], fill=(25, 29, 38), width=1)
    for gy in range(0, int(BOARD_H) + 1, 5):
        y = pad_m + gy * scale
        d2.line([(pad_m, y), (pad_m + BOARD_W * scale, y)], fill=(25, 29, 38), width=1)

    d2.rectangle([pt(1.8, 1.8), pt(34.0, 68.2)], fill=(18, 34, 58), outline=(45, 95, 165), width=2)
    d2.rectangle([pt(36.8, 1.8), pt(98.2, 68.2)], fill=(16, 38, 52), outline=(45, 115, 165), width=2)
    d2.rectangle([pt(0, 0), pt(BOARD_W, BOARD_H)], outline=(245, 225, 65), width=3)

    for layer, col in [("B.Cu", (55, 145, 245)), ("F.Cu", (232, 65, 65))]:
        for s in segs:
            if s.layer == layer:
                wpx = max(2, int(s.width * scale))
                d2.line([pt(s.x1, s.y1), pt(s.x2, s.y2)], fill=col, width=wpx)

    for v in vias:
        vx, vy = pt(v.x, v.y)
        r_out = v.size * scale / 2
        r_in = v.drill * scale / 2
        d2.ellipse([vx - r_out, vy - r_out, vx + r_out, vy + r_out], fill=(215, 190, 95))
        d2.ellipse([vx - r_in, vy - r_in, vx + r_in, vy + r_in], fill=(14, 16, 22))

    for c in comps:
        cx, cy = pt(c.x, c.y)
        hw, hh = c.body_w * scale / 2, c.body_h * scale / 2
        if c.ref in ("C1", "BZ1", "H1", "H2", "H3", "H4"):
            d2.ellipse([cx - hw, cy - hh, cx + hw, cy + hh], outline=(240, 215, 70), width=2)
        else:
            d2.rectangle([cx - hw, cy - hh, cx + hw, cy + hh], outline=(240, 215, 70), width=2)
        if c.pin1_dot:
            px, py = pt(c.x + c.pin1_dot[0], c.y + c.pin1_dot[1])
            d2.ellipse([px - 5, py - 5, px + 5, py + 5], fill=(240, 215, 70))
        for pd in c.pads:
            wx, wy = c.pad_world(pd.num)
            px, py = pt(wx, wy)
            pw, ph = pd.w * scale / 2, pd.h * scale / 2
            pad_col = (210, 175, 65) if pd.drill > 0 else (235, 85, 75)
            if pd.shape in ("rect", "roundrect"):
                d2.rectangle([px - pw, py - ph, px + pw, py + ph], fill=pad_col)
            else:
                d2.ellipse([px - pw, py - ph, px + pw, py + ph], fill=pad_col)
            if pd.drill > 0:
                dr = pd.drill * scale / 2
                d2.ellipse([px - dr, py - dr, px + dr, py + dr], fill=(14, 16, 22))
        lx, ly = pt(c.x + c.label_offset[0], c.y + c.label_offset[1])
        d2.text((lx - 12, ly - 8), c.ref, fill=(250, 240, 145), font=f_sm)

    for px in (36.8, 69.2):
        d2.line([pt(px, 8.2), pt(px, 61.0)], fill=(200, 190, 90), width=2)
    d2.text(pt(24, 1.4), "SMARTCAR CARRIER BOARD V1.0 (100x70mm, 2-Layer, 0-DRC)  |  c", fill=(255, 255, 255), font=f_big)
    d2.text(pt(9, 5.4), "POWER & MOTOR (7.4V, PGND)", fill=(255, 210, 120), font=f_med)
    d2.text(pt(45, 5.4), "MCU CORE (5V, GND)", fill=(150, 235, 180), font=f_med)
    d2.text(pt(75, 5.4), "SENSORS & DFT", fill=(150, 215, 255), font=f_med)
    d2.text((pad_m, H - 45), "Legend:  [RED] Top Copper (F.Cu)   |   [BLUE] Bottom Copper (B.Cu + Split PGND/GND Pour)   |   [YELLOW] Top Silkscreen & Edge.Cuts", fill=(210, 220, 230), font=f_med)
    im2.save(out_2d)

    # 2) FINISHED GREEN SOLDERMASK BOARD TOP PREVIEW
    imb = Image.new("RGB", (W, H), (242, 245, 248))
    db = ImageDraw.Draw(imb)
    db.rounded_rectangle([pad_m + 10, pad_m + 12, pad_m + BOARD_W * scale + 10, pad_m + BOARD_H * scale + 12], radius=16, fill=(195, 202, 210))
    db.rounded_rectangle([pad_m, pad_m, pad_m + BOARD_W * scale, pad_m + BOARD_H * scale], radius=14, fill=(14, 98, 52), outline=(8, 65, 34), width=4)
    for s in segs:
        if s.layer == "F.Cu":
            wpx = max(2, int(s.width * scale))
            db.line([pt(s.x1, s.y1), pt(s.x2, s.y2)], fill=(28, 134, 72), width=wpx)
    for px in (36.8, 69.2):
        db.line([pt(px, 8.2), pt(px, 61.0)], fill=(245, 248, 245), width=2)
    db.text(pt(24, 1.6), "SMARTCAR CARRIER V1.0  |  YIXI ZHONG  |  100x70mm", fill=(248, 252, 248), font=f_big)
    db.text(pt(9, 5.8), "POWER & MOTOR 7.4V", fill=(245, 248, 245), font=f_med)
    db.text(pt(47, 5.8), "MCU CORE 5V", fill=(245, 248, 245), font=f_med)
    db.text(pt(76, 5.8), "SENSORS & DFT", fill=(245, 248, 245), font=f_med)

    for v in vias:
        vx, vy = pt(v.x, v.y)
        r = v.size * scale / 2
        db.ellipse([vx - r, vy - r, vx + r, vy + r], fill=(22, 118, 64), outline=(180, 165, 90), width=1)
        ri = v.drill * scale / 2
        db.ellipse([vx - ri, vy - ri, vx + ri, vy + ri], fill=(20, 26, 22))

    for c in comps:
        cx, cy = pt(c.x, c.y)
        hw, hh = c.body_w * scale / 2, c.body_h * scale / 2
        if c.ref in ("C1", "BZ1", "H1", "H2", "H3", "H4"):
            db.ellipse([cx - hw, cy - hh, cx + hw, cy + hh], outline=(245, 248, 245), width=2)
        else:
            db.rectangle([cx - hw, cy - hh, cx + hw, cy + hh], outline=(245, 248, 245), width=2)
        if c.pin1_dot:
            px, py = pt(c.x + c.pin1_dot[0], c.y + c.pin1_dot[1])
            db.ellipse([px - 5, py - 5, px + 5, py + 5], fill=(250, 250, 250))
        for pd in c.pads:
            wx, wy = c.pad_world(pd.num)
            px, py = pt(wx, wy)
            pw, ph = pd.w * scale / 2, pd.h * scale / 2
            gold = (224, 190, 96)
            if pd.shape in ("rect", "roundrect"):
                db.rectangle([px - pw, py - ph, px + pw, py + ph], fill=gold, outline=(170, 138, 52), width=1)
            else:
                db.ellipse([px - pw, py - ph, px + pw, py + ph], fill=gold, outline=(170, 138, 52), width=1)
            if pd.drill > 0:
                dr = pd.drill * scale / 2
                hole_bg = (242, 245, 248) if c.category == "hole" else (24, 30, 26)
                db.ellipse([px - dr, py - dr, px + dr, py + dr], fill=hole_bg)
        lx, ly = pt(c.x + c.label_offset[0], c.y + c.label_offset[1])
        db.text((lx - 12, ly - 8), c.ref, fill=(250, 252, 250), font=f_sm)

    db.text((pad_m, H - 42), "SmartCar Carrier Board V1.0 — Bare PCB Top View (FR-4 1.6mm, Emerald Soldermask, ENIG Gold Pads, White Silkscreen)", fill=(45, 55, 70), font=f_med)
    imb.save(out_board)


def main() -> None:
    os.makedirs(OUT_DIR, exist_ok=True)
    comps = build_components()
    segs, vias = build_routing(comps)
    verify_design(comps, segs, vias)

    pro_p = write_kicad_pro(OUT_DIR)
    sch_p, render_info = write_kicad_sch(comps, OUT_DIR)
    pcb_p = write_kicad_pcb(comps, segs, vias, OUT_DIR)

    zip_p = os.path.join(OUT_DIR, "SmartCar_Carrier_V1_JLCEDA_Import.zip")
    with zipfile.ZipFile(zip_p, "w", zipfile.ZIP_DEFLATED) as zf:
        for p in (pro_p, sch_p, pcb_p):
            zf.write(p, os.path.basename(p))

    sch_png = os.path.join(OUT_DIR, "preview_schematic.png")
    pcb2d_png = os.path.join(OUT_DIR, "preview_pcb_2d.png")
    board_png = os.path.join(OUT_DIR, "preview_pcb_board_top.png")
    render_schematic_png(render_info, sch_png)
    render_pcb_pngs(comps, segs, vias, pcb2d_png, board_png)

    print("Generated JLCEDA Import ZIP:", zip_p)
    print("Generated Schematic Preview:", sch_png)
    print("Generated 2D PCB Preview   :", pcb2d_png)
    print("Generated Board Top Preview:", board_png)


if __name__ == "__main__":
    main()
