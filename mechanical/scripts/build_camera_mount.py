from build123d import *
import math

# Parametric USB Monocular Camera 25-Degree Downward-Pitched Look-Ahead Mount
# Fits standard 38x38mm UVC camera board (28x28mm M2.5 hole pattern, M12 lens bore)
BASE_W = 64.0              # Wide base with open side ears for unobstructed vertical M3 screws
BASE_D = 34.0              # Base depth (Y: -17..+17)
BASE_T = 3.6               # Base flange thickness
M3_R = 1.7                 # 3.4 mm clearance for M3 chassis bolts
M3_PITCH_X = 54.0          # X = +/-27.0 mm (completely outside side uprights)

TOWER_H = 29.0             # Lift optical axis above chassis top deck
PITCH_DEG = 25.0           # 25 deg downward look-ahead pitch (<45 deg self-supporting)
CAM_W = 44.0               # Faceplate width (X: -22..+22)
CAM_H = 40.0               # Faceplate height
CAM_T = 3.6                # Faceplate thickness
M25_R = 1.35               # 2.7 mm clearance for M2.5 camera board screws
M25_PITCH = 28.0           # 28x28 mm standard UVC board hole spacing
LENS_BORE_R = 8.5          # 17.0 mm clearance for M12 lens barrel

SIDE_WALL_T = 4.0          # Side upright wall thickness (flush with faceplate outer X)
SIDE_X = CAM_W / 2.0 - SIDE_WALL_T / 2.0  # +/-20.0 mm -> spans [18.0, 22.0]

cam_cy = 2.0
cam_cz = BASE_T + TOWER_H
p_rad = math.radians(PITCH_DEG)

# Exact world YZ corners of the rotated faceplate (-PITCH_DEG around +X)
def fp_yz(yl, zl):
    return (
        cam_cy + yl * math.cos(p_rad) + zl * math.sin(p_rad),
        cam_cz - yl * math.sin(p_rad) + zl * math.cos(p_rad),
    )

fb_y, fb_z = fp_yz(+CAM_T / 2.0, -CAM_H / 2.0)  # Front-bottom corner of faceplate
ft_y, ft_z = fp_yz(+CAM_T / 2.0, +CAM_H / 2.0)  # Front-top corner of faceplate
bt_y, bt_z = fp_yz(-CAM_T / 2.0, +CAM_H / 2.0)  # Back-top corner of faceplate

with BuildPart() as bp:
    # 1. Flat chassis base flange on Z=0
    with Locations((0, 0, BASE_T / 2.0)):
        Box(BASE_W, BASE_D, BASE_T)

    # 2. Twin side upright walls flush with faceplate outer X, front face, and top edge
    #    Every dihedral angle >= 65 deg and max overhang = 25 deg (100% FDM support-free!)
    for sx in (-SIDE_X, SIDE_X):
        with BuildSketch(Plane.YZ.offset(sx)):
            with BuildLine():
                Polyline(
                    (-15.0, BASE_T),
                    (fb_y, BASE_T),
                    (fb_y, fb_z),
                    (ft_y, ft_z),
                    (bt_y, bt_z),
                    (bt_y - 7.5, bt_z),
                    (-15.0, BASE_T + 8.0),
                    close=True,
                )
            make_face()
        extrude(amount=SIDE_WALL_T / 2.0, both=True)

    # 3. Rear cross-brace stiffener tying both uprights together
    with Locations((0, -13.2, BASE_T + 4.5)):
        Box(CAM_W, 3.6, 9.0)

    # 4. Pitched camera faceplate (-25 deg around X tilts +Y front face 25 deg downward)
    with Locations(Location((0, cam_cy, cam_cz), (-PITCH_DEG, 0, 0))):
        Box(CAM_W, CAM_T, CAM_H)

    # 5. Trim any geometry below Z=0 for guaranteed flat bed adhesion
    with Locations((0, 0, -10.0)):
        Box(120.0, 120.0, 20.0, mode=Mode.SUBTRACT)

    # 6. Cut central M12 lens clearance bore + 4x M2.5 mounting holes normal to pitched faceplate
    with Locations(Location((0, cam_cy, cam_cz), (90.0 - PITCH_DEG, 0, 0))):
        Cylinder(radius=LENS_BORE_R, height=24.0, mode=Mode.SUBTRACT)
    for mx in (-M25_PITCH / 2.0, M25_PITCH / 2.0):
        for mz in (-M25_PITCH / 2.0, M25_PITCH / 2.0):
            wy = cam_cy + mz * math.sin(p_rad)
            wz = cam_cz + mz * math.cos(p_rad)
            with Locations(Location((mx, wy, wz), (90.0 - PITCH_DEG, 0, 0))):
                Cylinder(radius=M25_R, height=20.0, mode=Mode.SUBTRACT)

    # 7. Rear USB cable routing notch (4.0 mm solid floor above base top)
    with Locations((0, -13.2, BASE_T + 6.8)):
        Box(12.0, 10.0, 5.6, mode=Mode.SUBTRACT)

    # 8. Base flange 2x M3 chassis mounting holes on open outer side ears
    for bx in (-M3_PITCH_X / 2.0, M3_PITCH_X / 2.0):
        with Locations((bx, 0.0, 0.0)):
            Cylinder(radius=M3_R, height=20.0, mode=Mode.SUBTRACT)

part = bp.part
part.label = "camera_25deg_pitch_mount"
part.color = Color(0.22, 0.62, 0.44)
result = part

if __name__ == "__main__":
    # Regenerate STEP/STL next to the other mechanical artifacts.
    import os
    _out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
    export_step(part, os.path.join(_out, "camera_25deg_pitch_mount.step"))
    export_stl(part, os.path.join(_out, "camera_25deg_pitch_mount.stl"))
    print("exported camera_25deg_pitch_mount.step/.stl")
