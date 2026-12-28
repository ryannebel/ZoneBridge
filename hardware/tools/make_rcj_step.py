"""Same Sky RCJ-2223 (RCJ-22 series) stacked dual RCA jack -> coloured STEP.

Dimensions are from the Same Sky RCJ-22 datasheet (mechanical drawing, page 2).
Model frame (KiCad 3D convention): origin = PCB pin 1, board top = z 0, Z up,
jack front (sockets) faces +Y.  Footprint y = -model Y.
d = distance behind the front plane; the front plane is at Y = +7.0.
"""
import math
import os

import cadquery as cq

PLANE = 7.0          # pin 1 is 7.0 mm behind the front plane
Z_A, Z_B = 20.7, 6.7  # jack A (upper, pin 3) and B (lower, pin 2) axis heights


def Y(d):
    return PLANE - d


def box(x0, x1, d0, d1, z0, z1):
    """Box from X range, depth range behind the front plane, Z range."""
    ya, yb = sorted((Y(d0), Y(d1)))
    return (cq.Workplane("XY").box(abs(x1 - x0), yb - ya, abs(z1 - z0), centered=False)
            .translate((min(x0, x1), ya, min(z0, z1))))


def cyl(x, z, y0, y1, r):
    ya, yb = sorted((y0, y1))
    return cq.Workplane("XY").add(
        cq.Solid.makeCylinder(r, yb - ya, cq.Vector(x, ya, z), cq.Vector(0, 1, 0)))


# ---------------------------------------------------------------- housing
X_B = 6.5            # moulded body half width
T_P = 2.7            # front plate thickness
body = box(-X_B, X_B, 0, T_P, 0.3, 27.6)                 # front plate
body = body.union(box(-X_B, X_B, 0, 11.2, 18.4, 23.7))    # upper jack body
body = body.union(box(-X_B, X_B, 0, 8.1, 8.8, 18.4))      # middle
body = body.union(box(-X_B, X_B, 0, 10.5, 5.0, 8.8))      # lower jack body
body = body.union(box(-X_B, X_B, 0, 6.2, 1.6, 5.0))       # base
body = body.union(box(-X_B, X_B, 0, 4.3, 25.2, 27.1))     # top ledge
body = body.union(box(X_B, 8.0, 0, T_P, 17.9, 27.6))      # ear (+X)
body = body.union(box(-5.0, 5.0, 9.0, 12.1, 0.0, 1.6))    # pin 2/3 stand-off
body = body.union(box(-1.5, 1.5, 6.2, 8.2, 0.0, 1.6))     # pin 1 stand-off

# side notch (+X) at z = 13.7 and the mounting wing (-X) with a 2.4 mm hole
notch = cyl(X_B + 0.2, 13.7, Y(T_P) - 0.1, Y(0) + 0.1, 1.9)
body = body.cut(notch)
wing = (cq.Workplane("XZ")
        .polyline([(-6.5, 22.5), (-8.0, 20.7), (-12.0, 16.0), (-12.0, 13.7),
                   (-8.0, 9.0), (-6.5, 8.0)]).close()
        .extrude(-T_P)                                   # XZ normal is -Y
        .translate((0, Y(T_P), 0)))
wing = wing.cut(cyl(-9.0, 13.7, Y(T_P) - 0.1, Y(0) + 0.1, 1.2))
body = body.union(wing)

# ---------------------------------------------------------------- barrels
parts = {"housing": body}
nickel = None
ins_red = None
ins_white = None
Y_FRONT = Y(0)
Y_TIP = Y_FRONT + 7.8

for name, z in (("A", Z_A), ("B", Z_B)):
    shell = cyl(0, z, Y_FRONT + 1.4, Y_TIP, 4.15).cut(
        cyl(0, z, Y_FRONT + 1.0, Y_TIP + 0.1, 3.65))      # 8.3 OD tube, 0.5 wall
    collar = cyl(0, z, Y_FRONT, Y_FRONT + 1.4, 5.1).cut(
        cyl(0, z, Y_FRONT - 0.1, Y_FRONT + 1.5, 3.65))    # 10.2 OD collar
    shell = shell.union(collar)
    insulator = cyl(0, z, Y_FRONT, Y_TIP - 1.0, 3.65).cut(
        cyl(0, z, Y_FRONT - 0.1, Y_TIP - 0.9, 1.6))       # insulator, recessed 1 mm
    pin_ctr = cyl(0, z, Y_FRONT + 2.0, Y_TIP - 1.6, 1.5).cut(
        cyl(0, z, Y_FRONT + 1.9, Y_TIP - 1.5, 0.65))      # centre contact tube
    nickel = shell if nickel is None else nickel.union(shell)
    parts["ins_" + name] = insulator
    parts["ctr_" + name] = pin_ctr

# ---------------------------------------------------------------- terminals
tin = (box(-0.5, 0.5, 6.75, 7.25, -4.0, 1.6)                  # pin 1 (d 7.0)
       .union(box(-4.5, -3.5, 10.0, 10.5, -4.7, 6.7))          # pin 2 (d 10.25), jack B
       .union(box(3.5, 4.5, 11.25, 11.75, -4.0, 21.0))         # pin 3 (d 11.5), jack A
       .union(box(-4.5, -3.5, 8.0, 10.5, 6.2, 6.7))            # B terminal reach
       .union(box(3.5, 4.5, 8.0, 11.75, 20.5, 21.0)))          # A terminal reach
for sx in (-1, 1):                                             # GND tabs (slot 1.7 x 3)
    tin = tin.union(box(sx * 7.25 - 0.85, sx * 7.25 + 0.85, 6.5, 8.5, -3.3, 1.0))

RED = cq.Color(0.80, 0.05, 0.05)
WHITE = cq.Color(0.93, 0.93, 0.90)
BLACK = cq.Color(0.08, 0.08, 0.09)
NICKEL = cq.Color(0.75, 0.75, 0.78)
TIN = cq.Color(0.85, 0.85, 0.88)

assy = cq.Assembly(name="RCJ-2223")
assy.add(parts["housing"], name="housing", color=BLACK)
assy.add(nickel, name="barrels", color=NICKEL)
assy.add(parts["ins_A"], name="insulator_A_red", color=RED)
assy.add(parts["ins_B"], name="insulator_B_white", color=WHITE)
assy.add(parts["ctr_A"], name="contact_A", color=NICKEL)
assy.add(parts["ctr_B"], name="contact_B", color=NICKEL)
assy.add(tin, name="terminals", color=TIN)

path = os.path.join(os.path.dirname(__file__), "..", "zonebridge_carrier.3dshapes", "RCJ-2223.step")
os.makedirs(os.path.dirname(path), exist_ok=True)
assy.save(path, "STEP")
print("wrote", os.path.normpath(path))
