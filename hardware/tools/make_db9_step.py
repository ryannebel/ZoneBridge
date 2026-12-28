"""Convert the Amphenol FCI LD09P13A4GV00LF IGES model into a STEP in the
zonebridge_carrier:LD09P13A4GV00LF footprint frame (origin = pin 1, board top = z0).

Usage: python make_db9_step.py <input.igs> <output.step>
"""
import sys
import cadquery as cq
from OCP.IGESControl import IGESControl_Reader
from OCP.gp import gp_Trsf, gp_Vec, gp_Ax1, gp_Pnt, gp_Dir
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
import math

PIN1_X, PIN1_Y, BOARD_Z = 5.475, 12.44, 0.9

rd = IGESControl_Reader()
rd.ReadFile(sys.argv[1])
rd.TransferRoots()
shape = rd.OneShape()

# IGES (x, y, z) -> model (PIN1_X - x, y - PIN1_Y, BOARD_Z - z): a 180 deg turn about Y
rot = gp_Trsf()
rot.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 1, 0)), math.pi)
shape = BRepBuilderAPI_Transform(shape, rot, True).Shape()
mv = gp_Trsf()
mv.SetTranslation(gp_Vec(PIN1_X, -PIN1_Y, BOARD_Z))
shape = BRepBuilderAPI_Transform(shape, mv, True).Shape()

asm = cq.Assembly()
asm.add(cq.Shape.cast(shape), name="LD09P13A4GV00LF", color=cq.Color(0.72, 0.72, 0.74, 1.0))
asm.save(sys.argv[2], "STEP")
bb = cq.Shape.cast(shape).BoundingBox()
print("bbox x", round(bb.xmin, 2), round(bb.xmax, 2), "y", round(bb.ymin, 2), round(bb.ymax, 2),
      "z", round(bb.zmin, 2), round(bb.zmax, 2))
