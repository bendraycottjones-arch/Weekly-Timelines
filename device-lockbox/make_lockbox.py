"""Flat device lock-box for a Bambu Lab P1S (256 x 256 x 256 mm bed).

iPad lies flat (phone stacked on top). Too long for one print, so the base is
two halves (A closed end w/ cable slots, B open end w/ padlock ear) glued
together with pegs + a floor tongue. The lid is two plates sliding in on rails;
the outer plate carries the hasp ear, so it traps the inner plate.

Usage: python3 make_lockbox.py 11|13 [out_dir]
"""
import sys, os
import numpy as np
from shapely.geometry import Polygon
import trimesh

SIZE = sys.argv[1] if len(sys.argv) > 1 else "11"
OUT = sys.argv[2] if len(sys.argv) > 2 else "."
DOVETAIL = len(sys.argv) > 3 and sys.argv[3] == "dovetail"   # interlocking lid joint (off by default)
IPAD = {"11": (250.0, 180.0), "13": (282.0, 216.0)}[SIZE]  # long, short edge (mm)
CASE, CLEAR = 30.0, 6.0     # chunky kids case: ~15 mm per side, plus 3 mm per side loose
CAV_Z = 62.0            # case-wrapped iPad up to ~25 thick, phone ~12, ~20 spare
WALL, FLOOR, END_C, END_O = 3.0, 4.0, 5.0, 6.0
COLLAR, GROOVE, LID_T, FIT = 6.0, 5.0, 8.0, 0.4
EAR_L, EAR_W, EAR_T, HOLE = 44.0, 40.0, 8.0, 16.0   # sized for an ~8 mm shackle
CABLE_W, CABLE_H = 18.0, 18.0      # straight part; plus a 45 deg gable on top (no supports)
SLOT_W, SLOT_Z0, SLOT_H = 18.0, 12.0, 30.0   # cage slots in the long walls, 45 deg gable tops
FLOOR_SLOT = (24.0, 50.0)           # floor slots (Y, X)
DT_N, DT_DEPTH, DT_ROOT, DT_TIP, DT_PITCH, DT_GAP = 6, 11.0, 12.0, 24.0, 32.0, 0.2   # lid dovetail teeth
LID_SLOT = (36.0, 60.0, 10.0)       # lid slot grid: size X, size Y, rib

L = IPAD[0] + CASE + CLEAR          # inner length (X)
W = IPAD[1] + CASE + CLEAR          # inner width  (Y)
ZT = FLOOR + CAV_Z + LID_T + 2.0            # top of base
XMAX = END_C + L + END_O
XS = END_C + L / 2                  # base seam
XL = XS + 25.0                      # lid split (offset from base seam)
Y0, Y1 = WALL, WALL + W
YO = Y1 + WALL
YC = (Y0 + Y1) / 2
ZC = ZT - 18.0


def box(x0, x1, y0, y1, z0, z1):
    m = trimesh.creation.box(extents=[x1 - x0, y1 - y0, z1 - z0])
    m.apply_translation([(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2])
    return m


def cyl_x(x0, x1, y, z, d):
    m = trimesh.creation.cylinder(radius=d / 2, height=x1 - x0, sections=48)
    m.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [0, 1, 0]))
    m.apply_translation([(x0 + x1) / 2, y, z])
    return m


def cyl_z(x, y, z0, z1, d):
    m = trimesh.creation.cylinder(radius=d / 2, height=z1 - z0, sections=64)
    m.apply_translation([x, y, (z0 + z1) / 2])
    return m


def _fix(m):
    if m.volume < 0:
        m.invert()
    return m


def prism_y(pts, y0, y1):
    """pts are (x, z); extruded along Y from y0 to y1."""
    m = trimesh.creation.extrude_polygon(Polygon(pts), height=y1 - y0)
    v = m.vertices
    return _fix(trimesh.Trimesh(np.column_stack([v[:, 0], v[:, 2] + y0, v[:, 1]]), m.faces.copy()))


def prism_x(pts, x0, x1):
    """pts are (y, z); extruded along X from x0 to x1."""
    m = trimesh.creation.extrude_polygon(Polygon(pts), height=x1 - x0)
    v = m.vertices
    return _fix(trimesh.Trimesh(np.column_stack([v[:, 2] + x0, v[:, 0], v[:, 1]]), m.faces.copy()))


def gable(c, z0, w, hs):
    """Slot outline with a 45 degree pointed top, so it prints without supports."""
    return [(c - w / 2, z0), (c + w / 2, z0), (c + w / 2, z0 + hs), (c, z0 + hs + w / 2), (c - w / 2, z0 + hs)]


def lid_slots(xa, xb, ya, yb, z0, z1):
    sw, sl, rib = LID_SLOT
    nx = int((xb - xa + rib) // (sw + rib)); ny = int((yb - ya + rib) // (sl + rib))
    wx = nx * sw + (nx - 1) * rib; wy = ny * sl + (ny - 1) * rib
    x0 = xa + (xb - xa - wx) / 2; y0 = ya + (yb - ya - wy) / 2
    return [box(x0 + i * (sw + rib), x0 + i * (sw + rib) + sw, y0 + j * (sl + rib), y0 + j * (sl + rib) + sl, z0 - 1, z1 + 1)
            for i in range(nx) for j in range(ny)]


U = lambda p: trimesh.boolean.union(p, engine="manifold")
D = lambda a, s: trimesh.boolean.difference([a] + s, engine="manifold")
I = lambda p: trimesh.boolean.intersection(p, engine="manifold")

PEGS = [(-3.9, ZC + 4), (YO + 3.9, ZC + 4)]   # in the solid part of the collar, below the lid groove
PEG_D, PEG_L = 3.6, 10.0


def full_base():
    p = [box(0, XMAX, 0, YO, 0, FLOOR),
         box(0, XMAX, 0, WALL, 0, ZT), box(0, XMAX, Y1, YO, 0, ZT),
         box(0, END_C, 0, YO, 0, ZT),
         box(XMAX - END_O, XMAX, 0, YO, 0, ZT - LID_T - 3.0),
         box(0, XMAX, -COLLAR, WALL, ZC, ZT), box(0, XMAX, Y1, YO + COLLAR, ZC, ZT),
         box(XMAX - 2, XMAX + EAR_L, YC - EAR_W / 2, YC + EAR_W / 2, ZT - LID_T - 3.5 - EAR_T, ZT - LID_T - 3.5)]
    b = U(p)
    gz0, gz1 = ZT - LID_T - 2 - FIT / 2, ZT - 2 + FIT / 2
    c = [box(END_C, XMAX + 1, Y0 - GROOVE, Y0 + .01, gz0, gz1),
         box(END_C, XMAX + 1, Y1 - .01, Y1 + GROOVE, gz0, gz1),
         box(END_C, XMAX - END_O, Y0, Y1, FLOOR, ZT + 1),
         cyl_z(XMAX + EAR_L - 16, YC, ZT - 40, ZT + 1, HOLE)]
    for yc in (YC, YC - 55):   # cable notches in the closed end wall
        c.append(prism_x(gable(yc, FLOOR, CABLE_W, CABLE_H), -1, END_C + 1))
    # cage: slots through both long walls (clear of the seam) ...
    for cx in list(np.linspace(19, XS - 19, 5)) + list(np.linspace(XS + 19, XMAX - END_O - 19, 5)):
        c.append(prism_y(gable(cx, SLOT_Z0, SLOT_W, SLOT_H), -1, YO + 1))
    # ... and through the floor
    fy, fx = FLOOR_SLOT
    for cx in (37, 99, 198, 260):
        for yc in np.linspace(26, YO - 26, 6):
            c.append(box(cx - fx / 2, cx + fx / 2, yc - fy / 2, yc + fy / 2, -1, FLOOR + 1))
    return D(b, c)


def halves():
    full = full_base()
    big = 1000
    A = I([full, box(-big, XS, -big, big, -big, big)])
    B = I([full, box(XS, big, -big, big, -big, big)])
    # pegs (A -> B) in collars, plus a floor tongue/groove
    pegs = [cyl_x(XS - 0.0, XS + PEG_L, y, z, PEG_D) for y, z in PEGS]
    A = U([A] + pegs + [box(XS, XS + 12, Y0, Y1, 1.0, FLOOR - 1.0)])
    B = D(B, [cyl_x(XS - 1, XS + PEG_L + 0.5, y, z, PEG_D + 0.5) for y, z in PEGS]
          + [box(XS - 1, XS + 12.5, Y0 - .01, Y1 + .01, 0.8, FLOOR - 0.8)])
    return A, B


def lids():
    y0, y1 = Y0 - GROOVE + FIT, Y1 + GROOVE - FIT
    z0, z1 = ZT - LID_T - 2, ZT - 2
    inner = D(box(END_C + FIT, XL - FIT / 2, y0, y1, z0, z1),
              lid_slots(END_C + FIT + 16, XL - FIT / 2 - 16, Y0 + 8, Y1 - 8, z0, z1))
    outer = U([box(XL + FIT / 2, XMAX, y0, y1, z0, z1),
               box(XMAX - 2, XMAX + EAR_L, YC - EAR_W / 2, YC + EAR_W / 2, z0, z1)])
    outer = D(outer, [cyl_z(XMAX + EAR_L - 16, YC, z0 - 1, z1 + 1, HOLE)]
              + lid_slots(XL + FIT / 2 + 16, XMAX - 20, Y0 + 8, Y1 - 8, z0, z1))
    if DOVETAIL:
        ys = [YC + (i - (DT_N - 1) / 2) * DT_PITCH for i in range(DT_N)]
        zlo, zhi = z0, z1
        teeth, sockets = [], []
        for yc in ys:
            r, t, d = DT_ROOT / 2, DT_TIP / 2, DT_DEPTH
            xr = XL + FIT / 2                      # where lid 2 starts
            # tooth on lid 2: narrow at its root, wide at the tip (locks against pulling apart)
            tooth = [(xr + 1, yc - r), (xr, yc - r), (xr - d, yc - t), (xr - d, yc + t), (xr, yc + r), (xr + 1, yc + r)]
            g = DT_GAP
            sock = [(xr + 1, yc - r - g), (xr, yc - r - g), (xr - d - g, yc - t - g), (xr - d - g, yc + t + g), (xr, yc + r + g), (xr + 1, yc + r + g)]
            for pts, lst in ((tooth, teeth), (sock, sockets)):
                m = trimesh.creation.extrude_polygon(Polygon(pts), height=zhi - zlo)
                m.apply_translation([0, 0, zlo]); lst.append(m)
        outer = U([outer] + teeth)
        inner = D(inner, sockets)
    return inner, outer


def bed(mesh, name):
    m = mesh.copy()
    lo, hi = m.bounds
    m.apply_translation([128 - (lo[0] + hi[0]) / 2, 128 - (lo[1] + hi[1]) / 2, -lo[2]])
    lo, hi = m.bounds
    s = hi - lo
    print(f"{name}: {s[0]:.0f} x {s[1]:.0f} x {s[2]:.0f} mm  watertight={m.is_watertight}  {m.volume/1000:.0f} cm3")
    assert s[0] < 255 and s[1] < 255, "too big for P1S"
    trimesh.Scene({name: m}).export(os.path.join(OUT, name + ".3mf"))


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    A, B = halves()
    li, lo_ = lids()
    pre = f"ipad{SIZE}_"
    bed(A, pre + "1_base_closed_end")
    bed(B, pre + "2_base_open_end")
    bed(li, pre + "3_lid_inner" + ("_dovetail" if DOVETAIL else ""))
    bed(lo_, pre + "4_lid_outer_hasp" + ("_dovetail" if DOVETAIL else ""))
    asm = lambda m: m
    print("inner cavity", L, "x", W, "x", CAV_Z)
