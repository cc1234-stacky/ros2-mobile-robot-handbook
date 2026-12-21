from build123d import *
import math

# Parametric HC-SR04 Ultrasonic +4-Degree Upward-Tilted Mount (FDM support-free, 0-DFM)
BASE_W = 62.0              # Base mounting flange width
BASE_D = 22.0              # Base mounting flange depth (Y: -11..+11)
BASE_T = 3.6               # Base flange thickness (>= 3x nozzle)
M3_CLEARANCE_R = 1.7       # 3.4 mm clearance hole for M3 chassis bolt
M3_SPACING = 34.0          # X = +/-17.0 mm (well clear of ribs & faceplate)

PLATE_W = 58.0             # Faceplate width (X: -29..+29)
PLATE_H = 26.5             # Faceplate height above base
PLATE_T = 3.6              # Faceplate thickness
TILT_DEG = 4.0             # +4 deg upward pitch clears floor tile seams

TRANSDUCER_R = 8.3         # 16.6 mm bore for 16.0 mm HC-SR04 barrels (+0.3mm radial clearance)
TRANSDUCER_SPACING = 26.0  # X = +/-13.0 mm (outer bore edge at +/-21.3 mm)
TRANSDUCER_Z = 15.5        # Bore centerline height above Z=0

RIB_T = 4.0                # Side gusset rib thickness (flush with plate outer edges)
RIB_X = PLATE_W / 2.0 - RIB_T / 2.0  # +/-27.0 mm -> spans [25.0, 29.0], 3.7 mm clear of bore!

tilt_rad = math.radians(TILT_DEG)
plate_center_y = BASE_D / 2.0 - PLATE_T / 2.0 - (PLATE_H / 2.0) * math.sin(tilt_rad)
plate_center_z = BASE_T + (PLATE_H / 2.0 - 1.5) * math.cos(tilt_rad)

with BuildPart() as bp:
    # 1. Flat base mounting flange seated on Z=0
    with Locations((0, 0, BASE_T / 2.0)):
        Box(BASE_W, BASE_D, BASE_T)

    # 2. Front faceplate pitched +4 deg upward (+Y normal tilted up 4 deg)
    with Locations(Location((0, plate_center_y, plate_center_z), (TILT_DEG, 0, 0))):
        Box(PLATE_W, PLATE_T, PLATE_H + 3.0)

    # 3. Twin trapezoidal side gusset ribs (flush with plate outer X, >=45 deg corners, 0 overhang)
    for sx in (-RIB_X, RIB_X):
        with BuildSketch(Plane.YZ.offset(sx)):
            with BuildLine():
                Polyline(
                    (-BASE_D / 2.0, BASE_T),
                    (-BASE_D / 2.0, BASE_T + 4.0),
                    (3.5, BASE_T + 20.0),
                    (7.6, BASE_T + 20.0),
                    (8.5, BASE_T),
                    close=True,
                )
            make_face()
        extrude(amount=RIB_T / 2.0, both=True)

    # 4. Trim any geometry below Z=0 for guaranteed 100% flat bed adhesion
    with Locations((0, 0, -10.0)):
        Box(120.0, 120.0, 20.0, mode=Mode.SUBTRACT)

    # 5. Cut dual HC-SR04 transducer bores perpendicular to the tilted faceplate
    for tx in (-TRANSDUCER_SPACING / 2.0, TRANSDUCER_SPACING / 2.0):
        with Locations(Location((tx, plate_center_y, TRANSDUCER_Z), (90.0 + TILT_DEG, 0, 0))):
            Cylinder(radius=TRANSDUCER_R, height=24.0, mode=Mode.SUBTRACT)

    # 6. Top HC-49S 4MHz crystal relief notch & bottom 4-pin header slot flush with BASE_T
    with Locations(Location((0, plate_center_y, BASE_T + PLATE_H - 1.0), (TILT_DEG, 0, 0))):
        Box(10.0, 16.0, 4.6, mode=Mode.SUBTRACT)
    with Locations((0, BASE_D / 2.0 - PLATE_T / 2.0, BASE_T + 2.1)):
        Box(11.5, 14.0, 4.2, mode=Mode.SUBTRACT)

    # 7. Cut 2x M3 chassis mounting holes on open base flange (clear of ribs & faceplate)
    for mx in (-M3_SPACING / 2.0, M3_SPACING / 2.0):
        with Locations((mx, -3.5, 0.0)):
            Cylinder(radius=M3_CLEARANCE_R, height=20.0, mode=Mode.SUBTRACT)

part = bp.part
part.label = "ultrasonic_4deg_mount"
part.color = Color(0.18, 0.52, 0.78)
result = part

if __name__ == "__main__":
    # Regenerate STEP/STL next to the other mechanical artifacts.
    import os
    _out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
    export_step(part, os.path.join(_out, "ultrasonic_4deg_mount.step"))
    export_stl(part, os.path.join(_out, "ultrasonic_4deg_mount.stl"))
    print("exported ultrasonic_4deg_mount.step/.stl")
