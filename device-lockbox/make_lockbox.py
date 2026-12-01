"""Flat device lock-box for a Bambu Lab P1S (256 x 256 x 256 mm bed).

iPad lies flat (phone stacked on top). Too long for one print, so the base is
two halves (A closed end w/ cable slots, B open end w/ padlock ear) glued
together with pegs + a floor tongue. The lid is two plates sliding in on rails;
the outer plate carries the hasp ear, so it traps the inner plate.

Usage: python3 make_lockbox.py 11|13 [out_dir]
"""
import sys, os
import numpy as np
import trimesh

SIZE = sys.argv[1] if len(sys.argv) > 1 else "11"
OUT = sys.argv[2] if len(sys.argv) > 2 else "."
IPAD = {"11": (250.0, 180.0), "13": (282.0, 216.0)}[SIZE]  # long, short edge (mm)
CASE, CLEAR = 30.0, 6.0     # chunky kids case: ~15 mm per side, plus 3 mm per side loose
CAV_Z = 62.0            # case-wrapped iPad up to ~25 thick, phone ~12, ~20 spare
WALL, FLOOR, END_C, END_O = 3.0, 4.0, 5.0, 6.0
COLLAR, GROOVE, LID_T, FIT = 6.0, 5.0, 8.0, 0.4
EAR_L, EAR_W, EAR_T, HOLE = 44.0, 40.0, 8.0, 16.0   # sized for an ~8 mm shackle
CABLE_W, CABLE_H = 14.0, 20.0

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
        c.append(box(-1, END_C + 1, yc - CABLE_W / 2, yc + CABLE_W / 2, FLOOR, FLOOR + CABLE_H))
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
    inner = box(END_C + FIT, XL - FIT / 2, y0, y1, z0, z1)
    outer = U([box(XL + FIT / 2, XMAX, y0, y1, z0, z1),
               box(XMAX - 2, XMAX + EAR_L, YC - EAR_W / 2, YC + EAR_W / 2, z0, z1)])
    outer = D(outer, [cyl_z(XMAX + EAR_L - 16, YC, z0 - 1, z1 + 1, HOLE)])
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
    bed(li, pre + "3_lid_inner")
    bed(lo_, pre + "4_lid_outer_hasp")
    asm = lambda m: m
    print("inner cavity", L, "x", W, "x", CAV_Z)
