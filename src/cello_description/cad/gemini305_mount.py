"""Orbbec Gemini 305 wrist mount for the Cello gripper (link6).

Builds gemini305_mount.stl (print-ready), the URDF meshes in ../meshes, and prints the
camera_link pose in link6 (copy it into urdf/gemini305_camera.urdf.xacro).
All coordinates are link6 frame, mm. Fingers point +z; the servo housing back face is at y=-19.1.
Run: python gemini305_mount.py   (needs: pip install manifold3d numpy)
"""
import math
import struct
import sys
from pathlib import Path

import numpy as np
from manifold3d import Manifold, OpType

# --- parameters -------------------------------------------------------------
TILT = 45.0  # deg, camera pitched toward the fingers
TARGET = (-0.4, 14.0, -5.0)  # aim point: between the fingers, just above the rail
CLEAR = 1.0  # gap camera <-> saddle
FIT = 0.3  # saddle clearance per side around the servo housing (glue gap)
WALL = 3.0  # saddle wall thickness
PLATE = 4.0  # camera plate thickness -> use M3x8 screws (camera allows 4.8mm insertion)
CAM_W, CAM_H, CAM_D = 42.0, 42.0, 23.0
M3_PITCH = 20.0  # rear M3 holes, centered, along camera width
FOV_H, FOV_V = 94.0 + 6, 68.0 + 6  # color FOV + tolerance, kept free of plastic

# Servo housing (measured from link6.STL) and rail envelope incl. gusset.
BOX = ((-13.4, 12.6), (-19.1, 26.1), (-101.2, -60.0))
RAIL = ((-70.0, 70.0), (-19.1, 30.0), (-60.0, -28.0))
SADDLE_Z = (-96.0, -64.0)  # stays above the wrist (link5 reaches z=-103, r<=33)

th = math.radians(TILT)
n = np.array([0.0, math.sin(th), math.cos(th)])  # view direction
v = np.array([0.0, math.cos(th), -math.sin(th)])  # toward the gripper (camera bottom)
u = np.array([1.0, 0.0, 0.0])  # camera width


def box(lo, hi):
    lo, hi = np.array(lo, float), np.array(hi, float)
    return Manifold.cube(tuple(hi - lo)).translate(tuple(lo))


def in_cam(m, c):
    """Place a manifold given in camera coords (u, v, n) at back-face center c."""
    M = np.column_stack([u, v, n, c])
    return m.transform(M.tolist())


# Camera back-face center: push it out (-y) until its closest corner clears the saddle,
# then slide along z so the optical axis hits TARGET.
saddle_back_y = BOX[1][0] - FIT - WALL
cy = saddle_back_y - CLEAR - (CAM_H / 2) * v[1] - CAM_D * n[1]
cz = TARGET[2] - (TARGET[1] - cy) / math.tan(th)
c = np.array([TARGET[0], cy, cz])

cam = in_cam(box((-CAM_W / 2, -CAM_H / 2, 0), (CAM_W / 2, CAM_H / 2, CAM_D)), c)
cam_keepout = in_cam(box((-CAM_W / 2 - 0.5, -CAM_H / 2 - 0.5, 0), (CAM_W / 2 + 0.5, CAM_H / 2 + 0.5, CAM_D + 1)), c)
L = 120.0
hx, hy = L * math.tan(math.radians(FOV_H / 2)), L * math.tan(math.radians(FOV_V / 2))
frustum = Manifold.hull_points(
    [(-10, -6, 0), (10, -6, 0), (-10, 6, 0), (10, 6, 0), (-hx, -hy, L), (hx, -hy, L), (-hx, hy, L), (hx, hy, L)]
)
frustum = in_cam(frustum.translate((0, 0, CAM_D)), c)

plate = in_cam(box((-CAM_W / 2, -CAM_H / 2, -PLATE), (CAM_W / 2, CAM_H / 2, 0)), c)
xin = (BOX[0][0] - FIT, BOX[0][1] + FIT)
saddle = box((xin[0] - WALL, saddle_back_y, SADDLE_Z[0]), (xin[1] + WALL, 5.0, SADDLE_Z[1]))
saddle_back = box((xin[0] - WALL, saddle_back_y, SADDLE_Z[0]), (xin[1] + WALL, saddle_back_y + WALL, SADDLE_Z[1]))
body = Manifold.batch_boolean([saddle, Manifold.batch_hull([saddle_back, plate])], OpType.Add)

housing = box((xin[0], BOX[1][0] - FIT, BOX[2][0] - 5), (xin[1], 40, BOX[2][1] + 1))
rail = box((RAIL[0][0], RAIL[1][0] - FIT, RAIL[2][0]), (RAIL[0][1], RAIL[1][1], RAIL[2][1]))
holes = [in_cam(Manifold.cylinder(PLATE + 2, 1.7, 1.7, 32).translate((sx, 0, -PLATE - 1)), c) for sx in (-M3_PITCH / 2, M3_PITCH / 2)]
mount = Manifold.batch_boolean([body, housing, rail, cam_keepout, frustum, *holes], OpType.Subtract)

# --- self-checks ------------------------------------------------------------
pts = mount.to_mesh().vert_properties[:, :3]
assert len(mount.decompose()) == 1, "mount fell apart into pieces"
assert (cam ^ mount).volume() < 1e-6, "camera intersects mount"
assert (cam ^ Manifold.batch_boolean([housing, rail], OpType.Add)).volume() < 1e-6, "camera hits gripper"
assert pts[:, 2].min() > -103.0 + 3 or np.hypot(pts[:, 0], pts[:, 1])[pts[:, 2] < -100].min() > 36, "wrist collision"
cpts = cam.to_mesh().vert_properties[:, :3]
assert cpts[:, 2].min() > -100 or np.hypot(cpts[:, 0], cpts[:, 1]).min() > 36, "camera hits wrist"


def write_stl(m, path):
    mesh = m.to_mesh()
    V, F = mesh.vert_properties[:, :3], mesh.tri_verts
    with open(path, "wb") as f:
        f.write(b"gemini305 mount".ljust(80, b" ") + struct.pack("<I", len(F)))
        for a, b, d in V[F]:
            nn = np.cross(b - a, d - a)
            nn = nn / (np.linalg.norm(nn) or 1)
            f.write(struct.pack("<12fH", *nn, *a, *b, *d, 0))


# Print orientation: back of the camera plate flat on the bed, everything else grows up from it.
R_print = np.vstack([u, v, n])  # rows: new x, y, z
printable = mount.transform(np.column_stack([R_print, -R_print @ c]).tolist())
printable = printable.translate((0, 0, -printable.bounding_box()[2]))
write_stl(printable, sys.argv[1] if len(sys.argv) > 1 else "gemini305_mount.stl")
# Same part and the camera body in link6 frame, for the URDF (urdf/gemini305_camera.urdf.xacro).
meshes = Path(__file__).resolve().parent.parent / "meshes"
write_stl(mount, meshes / "gemini305_mount.stl")
write_stl(cam, meshes / "gemini305_body.stl")

lens = c + CAM_D * n
rpy_p = -math.atan2(n[1], n[2])  # ROS camera_link: x forward(n), z up(-v)
print(f"camera back center (mm): {c.round(2)}  front center/lens: {lens.round(2)}")
print(f"lens->target distance: {np.linalg.norm(np.array(TARGET) - lens):.1f} mm (ideal range 70-500)")
print(f"mount volume {mount.volume() / 1000:.1f} cm3, bbox (link6) {np.array(mount.bounding_box()).round(1)}")
xa, za = n, -v
ya = np.cross(za, xa)
Rm = np.column_stack([xa, ya, za])
roll = math.atan2(Rm[2, 1], Rm[2, 2])
pitch = math.asin(-Rm[2, 0])
yaw = math.atan2(Rm[1, 0], Rm[0, 0])
print(f'URDF: <origin xyz="{lens[0]/1000:.4f} {lens[1]/1000:.4f} {lens[2]/1000:.4f}" rpy="{roll:.4f} {pitch:.4f} {yaw:.4f}"/>  (link6 -> camera_link, front glass center)')
