"""Parametric device lock-box for a Bambu Lab P1S (256 x 256 x 256 mm bed).

Concept: an upright "dock" box. The iPad (landscape) and a phone stand on their
long edge in one narrow slot. A lid slides in on rails along the top and a
two-ear hasp (base ear + lid ear stacked, one hole through both) takes a timer
padlock. Vertical slots in the closed end wall let charging cables out.

The box is printed standing up and rotated 45 degrees on the bed so the long
axis runs along the bed diagonal.

Usage:  python3 make_lockbox.py [out_dir]
"""
import sys, os
import numpy as np
import trimesh
from trimesh.transformations import rotation_matrix, translation_matrix

# ---------------- parameters (mm) ----------------
IPAD_LONG = 250.0      # iPad 11" long edge  (Pro 249.7 / Air 247.6 / A16 248.6)
IPAD_SHORT = 180.0     # iPad 11" short edge (Pro 177.5 / Air 178.5 / A16 179.5)
CASE_ALLOW = 12.0      # extra for a slim case (both dims)
CLEAR = 4.0            # loose fit clearance
SLOT_W = 36.0          # inner thickness: iPad+case (~14) + phone+case (~12) + air
WALL = 3.0
FLOOR = 3.0
END_CLOSED = 5.0       # closed end wall (cable slots)
END_OPEN = 6.0         # open end wall (holds the base padlock ear)
COLLAR_EXT = 6.0       # collar thickness added outside the wall for rails
GROOVE_D = 5.0
LID_T = 5.0
FIT = 0.4              # lid / groove clearance
EAR_LEN, EAR_W, EAR_T, HOLE_D = 22.0, 22.0, 5.0, 12.0
CABLE_W = 14.0
CABLE_Z0, CABLE_Z1 = 20.0, 150.0
FOOT_X, FOOT_T = 100.0, 4.0

L = IPAD_LONG + CASE_ALLOW + CLEAR      # inner length
H = IPAD_SHORT + CASE_ALLOW + CLEAR     # inner depth
ZT = FLOOR + H + 7.0                    # top of base (lid bottom sits at ZT-7)
XMAX = END_CLOSED + L + END_OPEN
Y_IN0, Y_IN1 = WALL, WALL + SLOT_W
Y_OUT1 = Y_IN1 + WALL
YC = (Y_IN0 + Y_IN1) / 2


def box(x0, x1, y0, y1, z0, z1):
    m = trimesh.creation.box(extents=[x1 - x0, y1 - y0, z1 - z0])
    m.apply_translation([(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2])
    return m


def cyl_z(x, y, z0, z1, d):
    m = trimesh.creation.cylinder(radius=d / 2, height=z1 - z0, sections=64)
    m.apply_translation([x, y, (z0 + z1) / 2])
    return m


def rib(x, y_far, y_wall, z_top):
    """Triangular gusset (YZ profile) extruded 4 mm along X, centred on x."""
    pts = [(y_far, 0), (y_wall, 0), (y_wall, z_top)]
    m = trimesh.creation.extrude_triangulation(
        vertices=np.array(pts, float), faces=np.array([[0, 1, 2]]), height=4.0)
    # extrude is along +Z of (a,b) plane; map (a,b,h)->(x=h, y=a, z=b)
    v = m.vertices.copy()
    m.vertices = np.column_stack([v[:, 2] + x - 2.0, v[:, 0], v[:, 1]])
    m.fix_normals()
    return m


def union(parts):
    return trimesh.boolean.union(parts, engine="manifold")


def diff(a, subs):
    return trimesh.boolean.difference([a] + subs, engine="manifold")


def build_base():
    ZC = ZT - 14.0   # collar bottom
    parts = [
        box(0, XMAX, 0, Y_OUT1, 0, FLOOR),                              # floor
        box(0, XMAX, 0, WALL, 0, ZT),                                   # long wall A
        box(0, XMAX, Y_IN1, Y_OUT1, 0, ZT),                             # long wall B
        box(0, END_CLOSED, 0, Y_OUT1, 0, ZT),                           # closed end
        box(XMAX - END_OPEN, XMAX, 0, Y_OUT1, 0, ZT - 8.0),             # open end (low)
        box(0, XMAX, -COLLAR_EXT, WALL, ZC, ZT),                        # collar A
        box(0, XMAX, Y_IN1, Y_OUT1 + COLLAR_EXT, ZC, ZT),               # collar B
        # base hasp ear, fused to the low end wall, below the lid ear
        box(XMAX - 2, XMAX + EAR_LEN, YC - EAR_W / 2, YC + EAR_W / 2,
            ZT - 8.5 - EAR_T, ZT - 8.5),
        # anti-tip foot plate + gussets (centre of box only, keeps the 45deg bounding box small)
        box(XMAX / 2 - FOOT_X / 2, XMAX / 2 + FOOT_X / 2, -36, Y_OUT1 + 36, 0, FOOT_T),
    ]
    for xr in (XMAX / 2 - 40, XMAX / 2 + 40):
        parts.append(rib(xr, -36, 0, 70))
        parts.append(rib(xr, Y_OUT1 + 36, Y_OUT1, 70))
    base = union(parts)

    cuts = []
    # lid grooves (open to the open end, cut from the inner faces)
    gz0, gz1 = ZT - 7.0 - FIT / 2, ZT - 2.0 + FIT / 2
    cuts.append(box(END_CLOSED, XMAX + 1, Y_IN0 - GROOVE_D, Y_IN0 + 0.01, gz0, gz1))
    cuts.append(box(END_CLOSED, XMAX + 1, Y_IN1 - 0.01, Y_IN1 + GROOVE_D, gz0, gz1))
    # cavity must stay clear up to the lid underside, between the collars
    cuts.append(box(END_CLOSED, XMAX - END_OPEN, Y_IN0, Y_IN1, FLOOR, ZT + 1))
    # cable slots in closed end wall
    for yc in (Y_IN0 + SLOT_W * 0.27, Y_IN0 + SLOT_W * 0.73):
        cuts.append(box(-1, END_CLOSED + 1, yc - CABLE_W / 2, yc + CABLE_W / 2,
                        CABLE_Z0, CABLE_Z1))
    # padlock hole through base ear
    cuts.append(cyl_z(XMAX + EAR_LEN - 8, YC, ZT - 20, ZT, HOLE_D))
    return diff(base, cuts)


def build_lid():
    x0 = END_CLOSED + FIT
    lid_end = XMAX                      # lid is flush with the open end when closed
    y0 = Y_IN0 - GROOVE_D + FIT
    y1 = Y_IN1 + GROOVE_D - FIT
    z0, z1 = ZT - 7.0, ZT - 2.0
    parts = [box(x0, lid_end, y0, y1, z0, z1),
             box(lid_end - 2, lid_end + EAR_LEN, YC - EAR_W / 2, YC + EAR_W / 2, z0, z1)]
    lid = union(parts)
    # pull-lip / grip ridges on top (small, printable)
    lid = diff(lid, [cyl_z(lid_end + EAR_LEN - 8, YC, z0 - 1, z1 + 1, HOLE_D)])
    # move to z=0 for printing flat-on-edge orientation handled below
    lid.apply_translation([0, 0, -z0])
    return lid


def place_on_bed(mesh, name, extra_rot_deg=45.0):
    """Rotate about Z, drop onto the bed at z=0 and centre on a 256 mm plate."""
    m = mesh.copy()
    m.apply_transform(rotation_matrix(np.radians(extra_rot_deg), [0, 0, 1]))
    lo, hi = m.bounds
    m.apply_translation([128 - (lo[0] + hi[0]) / 2, 128 - (lo[1] + hi[1]) / 2, -lo[2]])
    lo, hi = m.bounds
    print(f"{name}: bbox on bed {hi[0]-lo[0]:.1f} x {hi[1]-lo[1]:.1f} x {hi[2]-lo[2]:.1f} mm, "
          f"watertight={m.is_watertight}, volume={m.volume/1000:.0f} cm3")
    assert hi[0]-lo[0] < 254 and hi[1]-lo[1] < 254 and hi[2] < 254, "does not fit P1S"
    return m


if __name__ == "__main__":
    out = sys.argv[1] if len(sys.argv) > 1 else "."
    os.makedirs(out, exist_ok=True)
    base = build_base()
    lid = build_lid()
    # lid is a flat plate: print it flat-on-bed, rotated so its long axis fits the diagonal
    lid_flat = lid.copy()
    for name, mesh, rot in (("lockbox_base", base, 45.0), ("lockbox_lid", lid_flat, 45.0)):
        m = place_on_bed(mesh, name, rot)
        trimesh.Scene({name: m}).export(os.path.join(out, name + ".3mf"))
    # assembled preview (for checking only)
    lid_asm = lid.copy(); lid_asm.apply_translation([0, 0, ZT - 7.0])
    trimesh.Scene({"base": base, "lid": lid_asm}).export(os.path.join(out, "preview_assembled.stl"))
