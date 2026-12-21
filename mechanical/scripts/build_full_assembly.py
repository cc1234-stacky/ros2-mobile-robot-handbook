from build123d import *
import os

_MECH_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")

# Full SmartCar 3D Mechanical Assembly (ROS REP-103 Frame: +X Forward, +Y Left, +Z Up, Z=0 Ground)
# Imports the 3 verified FDM-ready STEP sensor brackets and mates them onto the 2-deck chassis
# with exact zero-interference physical stack-up matching urdf/smartcar.urdf.

WHEEL_R = 32.5             # 65 mm diameter drive wheels
WHEEL_W = 26.0
WHEEL_TRACK = 145.0        # Y = +/-72.5 mm
Z_AXLE = WHEEL_R           # 32.5 mm
Z_LOWER_BOT = 42.0
DECK_T = 3.0
Z_LOWER_TOP = Z_LOWER_BOT + DECK_T   # 45.0 mm
STANDOFF_H = 30.0
Z_UPPER_BOT = Z_LOWER_TOP + STANDOFF_H  # 75.0 mm
Z_UPPER_TOP = Z_UPPER_BOT + DECK_T      # 78.0 mm

# 1. Lower Chassis Deck (180 x 126 x 3 mm) with side wheel-well cutouts
with BuildPart() as bp_lower:
    with Locations((0.0, 0.0, Z_LOWER_BOT + DECK_T / 2.0)):
        Box(180.0, 126.0, DECK_T)
    for sy in (-1.0, 1.0):
        with Locations((0.0, sy * 58.5, Z_LOWER_BOT + DECK_T / 2.0)):
            Box(74.0, 12.0, DECK_T + 2.0, mode=Mode.SUBTRACT)
    fillet(bp_lower.edges().filter_by(Axis.Z), 4.0)
lower_deck = bp_lower.part
lower_deck.label = "chassis_lower_deck"
lower_deck.color = Color(0.16, 0.19, 0.24)

# 2. Upper Chassis Deck (176 x 116 x 3 mm)
with BuildPart() as bp_upper:
    with Locations((0.0, 0.0, Z_UPPER_BOT + DECK_T / 2.0)):
        Box(176.0, 116.0, DECK_T)
    fillet(bp_upper.edges().filter_by(Axis.Z), 6.0)
upper_deck = bp_upper.part
upper_deck.label = "chassis_upper_deck"
upper_deck.color = Color(0.20, 0.24, 0.30)

# 3. 4x Brass M3 Standoffs (fused as a single named hardware group or individual mated solids)
standoffs = []
for idx, (sx, sy) in enumerate(((-68.0, -46.0), (-68.0, 46.0), (68.0, -46.0), (68.0, 46.0))):
    with BuildPart() as bp_st:
        with Locations((sx, sy, Z_LOWER_TOP + STANDOFF_H / 2.0)):
            Cylinder(radius=3.2, height=STANDOFF_H)
    st = bp_st.part
    st.label = f"m3_standoff_{idx + 1}"
    st.color = Color(0.78, 0.62, 0.22)
    standoffs.append(st)

# 4. Left & Right TT DC Gear Motors + Output Shafts (mated to Z_LOWER_BOT=42.0 and wheels at |Y|=59.5)
motors = []
wheels = []
for side, sy in (("left", +1.0), ("right", -1.0)):
    with BuildPart() as bp_mot:
        with Locations((-16.0, sy * 38.0, 32.5)):
            Box(64.0, 20.0, 19.0)  # Z: 23.0..42.0 flush with lower deck bottom
        with Locations((0.0, sy * 53.75, Z_AXLE)):
            with Locations(Rotation(90.0, 0.0, 0.0)):
                Cylinder(radius=3.5, height=11.5)  # spans |Y|=48.0..59.5 flush with motor & wheel
    mot = bp_mot.part
    mot.label = f"tt_gear_motor_{side}"
    mot.color = Color(0.92, 0.72, 0.12)
    motors.append(mot)

    with BuildPart() as bp_whl:
        with Locations((0.0, sy * (WHEEL_TRACK / 2.0), Z_AXLE)):
            with Locations(Rotation(90.0, 0.0, 0.0)):
                Cylinder(radius=WHEEL_R, height=WHEEL_W)
        # Outer rim dish recess for realistic wheel appearance
        with Locations((0.0, sy * (WHEEL_TRACK / 2.0 + WHEEL_W / 2.0 - 2.0), Z_AXLE)):
            with Locations(Rotation(90.0, 0.0, 0.0)):
                Cylinder(radius=22.0, height=5.0, mode=Mode.SUBTRACT)
    whl = bp_whl.part
    whl.label = f"drive_wheel_{side}"
    whl.color = Color(0.14, 0.14, 0.16)
    wheels.append(whl)

# 5. Rear Omnidirectional Support Caster (X=-72, Y=0, flush Z=0 ground to Z=42 lower deck)
with BuildPart() as bp_cas:
    with Locations((-72.0, 0.0, 39.0)):
        Box(24.0, 24.0, 6.0)
    with Locations((-72.0, 0.0, 23.0)):
        Cylinder(radius=10.5, height=26.0)
    with Locations((-72.0, 0.0, 9.0)):
        Sphere(radius=9.0)
caster = bp_cas.part
caster.label = "rear_caster_wheel"
caster.color = Color(0.70, 0.73, 0.77)

# 6. 2S 18650 LiPo Battery Pack (70 x 38 x 20 mm on lower deck Z=45..65)
with BuildPart() as bp_bat:
    with Locations((-32.0, 0.0, Z_LOWER_TOP + 10.0)):
        Box(70.0, 38.0, 20.0)
battery = bp_bat.part
battery.label = "battery_2s_7v4_pack"
battery.color = Color(0.14, 0.36, 0.74)

# 7. Self-Designed 100x70mm PCB Carrier Board + Standoffs + Key Tall Components (Z=78..100)
with BuildPart() as bp_pcb:
    # 4x M3 6mm PCB standoffs resting flush on upper deck Z=78..84
    for px in (-61.0, 31.0):
        for py in (-31.0, 31.0):
            with Locations((px, py, Z_UPPER_TOP + 3.0)):
                Cylinder(radius=2.8, height=6.0)
    # 100x70x1.6 mm emerald green FR4 board (X: -65..+35, Y: -35..+35, Z: 84.0..85.6)
    with Locations((-15.0, 0.0, Z_UPPER_TOP + 6.8)):
        Box(100.0, 70.0, 1.6)
    # Arduino Nano U2 envelope, TB6612FNG U3, 1000uF C1 cap, LM7805 U1, Buzzer BZ1
    with Locations((-15.0, 0.0, Z_UPPER_TOP + 11.6)):
        Box(44.0, 18.0, 8.0)   # U2 Arduino Nano on female headers
    with Locations((-48.0, 18.0, Z_UPPER_TOP + 14.6)):
        Cylinder(radius=5.0, height=14.0)  # C1 1000uF electrolytic cap
    with Locations((-48.0, -14.0, Z_UPPER_TOP + 11.6)):
        Box(10.0, 5.0, 8.0)    # U1 LM7805 regulator
    with Locations((18.0, -16.0, Z_UPPER_TOP + 12.6)):
        Cylinder(radius=6.0, height=10.0)  # BZ1 buzzer
pcb_carrier = bp_pcb.part
pcb_carrier.label = "smartcar_carrier_v1_pcb"
pcb_carrier.color = Color(0.08, 0.46, 0.24)

# 8. IR Shroud Mounting Spacers (2x 14 mm spacers connecting Lower Deck Z=42 to IR Shroud Z=28)
ir_spacers = []
for side, sy in (("left", +41.4), ("right", -41.4)):
    with BuildPart() as bp_sp:
        with Locations((62.0, sy, 35.0)):
            Cylinder(radius=3.5, height=14.0)
    sp = bp_sp.part
    sp.label = f"ir_shroud_spacer_{side}"
    sp.color = Color(0.78, 0.62, 0.22)
    ir_spacers.append(sp)

# 9. Import verified 4-Ch IR Anti-Glare Shroud (flipped skirt-down, Z=13.4..28.0 mm above ground!)
ir_shroud = import_step(os.path.join(_MECH_DIR, "ir_4ch_light_shroud.step"))
ir_shroud = ir_shroud.moved(Location((62.0, 0.0, 28.0), (180.0, 0.0, -90.0)))
ir_shroud.label = "ir_4ch_light_shroud"
ir_shroud.color = Color(0.22, 0.25, 0.30)

# 10. Import verified HC-SR04 +4 deg Ultrasonic Mount (front upper deck Z=78..108.2, X=63..85.1)
us_mount = import_step(os.path.join(_MECH_DIR, "ultrasonic_4deg_mount.step"))
us_mount = us_mount.moved(Location((74.0, 0.0, Z_UPPER_TOP), (0.0, 0.0, -90.0)))
us_mount.label = "ultrasonic_4deg_mount"
us_mount.color = Color(0.18, 0.52, 0.78)

# 11. Camera Gantry Bridge (straddles PCB cleanly at Y=+/-44 mm, deck Z=108..112 mm -> lens at Z=144.6 mm!)
with BuildPart() as bp_gantry:
    for sy in (-44.0, +44.0):
        with Locations((42.0, sy, Z_UPPER_TOP + 15.0)):
            Box(34.0, 8.0, 30.0)   # Z: 78..108, Y: +/-40..48 (5 mm clear of PCB Y=+/-35!)
    with Locations((42.0, 0.0, Z_UPPER_TOP + 32.0)):
        Box(34.0, 96.0, 4.0)       # Z: 108..112 bridge top deck
gantry = bp_gantry.part
gantry.label = "camera_gantry_bridge"
gantry.color = Color(0.32, 0.36, 0.42)

# 12. Import verified USB Camera 25 deg Pitch Mount (flush on gantry Z=112 -> optical axis Z=144.6 mm!)
cam_mount = import_step(os.path.join(_MECH_DIR, "camera_25deg_pitch_mount.step"))
cam_mount = cam_mount.moved(Location((42.0, 0.0, Z_UPPER_TOP + 34.0), (0.0, 0.0, -90.0)))
cam_mount.label = "camera_25deg_pitch_mount"
cam_mount.color = Color(0.22, 0.62, 0.44)

assembly = Compound(
    label="smartcar_full_assembly",
    children=[
        lower_deck,
        upper_deck,
        *standoffs,
        *motors,
        *wheels,
        caster,
        battery,
        pcb_carrier,
        *ir_spacers,
        ir_shroud,
        us_mount,
        gantry,
        cam_mount,
    ],
)
result = assembly

if __name__ == "__main__":
    export_step(assembly, os.path.join(_MECH_DIR, "smartcar_full_assembly.step"))
    print("exported smartcar_full_assembly.step")
