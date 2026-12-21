from build123d import *

# Parametric 4-Channel IR Reflective Sensor Anti-Glare Light Shroud & Mount
# Prevents window sunlight saturation & optical crosstalk between adjacent IR channels
INNER_W = 68.0             # Fits 4-ch IR sensor PCB (68 x 18 mm)
INNER_D = 18.0
WALL_T = 2.4
TOP_T = 2.6
SKIRT_H = 12.0             # Optical skirt shielding downward to ~8-10mm above track
OUTER_W = INNER_W + 2.0 * WALL_T
OUTER_D = INNER_D + 2.0 * WALL_T
TOTAL_H = TOP_T + SKIRT_H

EAR_W = 10.0               # Side M3 mounting flanges
EAR_T = 3.2
M3_R = 1.7
M3_PITCH_X = OUTER_W + EAR_W  # 82.8 mm hole-to-hole

CH_X = (-24.0, -8.0, 8.0, 24.0)  # 16mm pitch across 4 optical channels
BAFFLE_X = (-16.0, 0.0, 16.0)    # Internal crosstalk dividers between channels
BAFFLE_T = 2.0

# Model upside-down? Print top-down (top plate at Z=0, skirt walls growing upward to Z=TOTAL_H -> 0 supports!)
with BuildPart() as bp:
    # 1. Outer shroud block (top deck at Z=0..TOP_T, skirt walls Z=TOP_T..TOTAL_H)
    with Locations((0, 0, TOTAL_H / 2.0)):
        Box(OUTER_W, OUTER_D, TOTAL_H)

    # 2. Hollow out 4 separate optical light chambers (automatically leaves 2.0mm anti-crosstalk baffles!)
    chamber_w = 14.0
    for cx in CH_X:
        with Locations((cx, 0, TOP_T + SKIRT_H / 2.0 + 0.5)):
            Box(chamber_w, INNER_D, SKIRT_H + 1.0, mode=Mode.SUBTRACT)

    # 3. Cut 4x top potentiometer tuning access holes (Ø6.0mm) & 1x rear 6-pin cable egress slot
    for cx in CH_X:
        with Locations((cx, -3.0, 0.0)):
            Cylinder(radius=3.0, height=TOP_T * 4.0, mode=Mode.SUBTRACT)
    with Locations((0, -OUTER_D / 2.0, TOP_T + 3.0)):
        Box(18.0, WALL_T * 3.0, 6.0, mode=Mode.SUBTRACT)

    # 4. Add left & right M3 chassis mounting ears flush with Z=0 (flat print bed)
    for sx in (-(OUTER_W / 2.0 + EAR_W / 2.0), +(OUTER_W / 2.0 + EAR_W / 2.0)):
        with Locations((sx, 0, EAR_T / 2.0)):
            Box(EAR_W + 2.0, 14.0, EAR_T)

    # 5. Cut M3 mounting holes through both ears
    for sx in (-(OUTER_W / 2.0 + EAR_W / 2.0), +(OUTER_W / 2.0 + EAR_W / 2.0)):
        with Locations((sx, 0, 0.0)):
            Cylinder(radius=M3_R, height=15.0, mode=Mode.SUBTRACT)

part = bp.part
part.label = "ir_4ch_light_shroud"
part.color = Color(0.24, 0.28, 0.34)
result = part

if __name__ == "__main__":
    # Regenerate STEP/STL next to the other mechanical artifacts.
    import os
    _out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
    export_step(part, os.path.join(_out, "ir_4ch_light_shroud.step"))
    export_stl(part, os.path.join(_out, "ir_4ch_light_shroud.stl"))
    print("exported ir_4ch_light_shroud.step/.stl")
