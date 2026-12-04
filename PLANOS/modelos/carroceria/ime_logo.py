"""Insignia IME en relieve (cara +Z, centrada en el origen, apoyada en Z=0)."""
import cadquery as cq
from OCP.gp import gp_GTrsf, gp_Mat
from OCP.BRepBuilderAPI import BRepBuilderAPI_GTransform

FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSerifCondensed-Bold.ttf"

def _scale_xy(shape, sx, sy):
    g = gp_GTrsf(); g.SetVectorialPart(gp_Mat(sx, 0, 0, 0, sy, 0, 0, 0, 1))
    return cq.Shape.cast(BRepBuilderAPI_GTransform(shape.wrapped, g, True).Shape())

def rrect(w, h, r, t, z=0):
    return cq.Workplane("XY").rect(w, h).extrude(t).edges("|Z").fillet(r).translate((0, 0, z))

def ime_badge(w, h, base=0.6, relief=0.6):
    r = min(w, h) * 0.16
    b = rrect(w, h, r, base)
    ins = max(0.7, w * 0.06); lw = max(0.6, w * 0.045)
    frame = rrect(w - 2 * ins, h - 2 * ins, max(r - ins, 0.5), relief, base).cut(
        rrect(w - 2 * (ins + lw), h - 2 * (ins + lw), max(r - ins - lw, 0.3), relief + 1, base - 0.5))
    tw, th = w - 2 * (ins + lw) - 2 * max(0.5, w * 0.04), h - 2 * (ins + lw) - 2 * max(0.5, h * 0.05)
    txt = cq.Workplane("XY").text("IME", 10, relief, fontPath=FONT, kind="bold", halign="center", valign="center", combine=False).val()
    bb = txt.BoundingBox()
    txt = _scale_xy(txt.translate(cq.Vector(-bb.center.x, -bb.center.y, 0)), tw / bb.xlen, th / bb.ylen)
    letters = cq.Workplane("XY").add(txt.translate(cq.Vector(0, 0, base)))
    return b.union(frame).union(letters)

if __name__ == "__main__":
    s = ime_badge(18, 22)
    print(s.val().isValid(), [round(v, 2) for v in (s.val().BoundingBox().xlen, s.val().BoundingBox().ylen, s.val().BoundingBox().zlen)])
    cq.exporters.export(s, "ime.stl", tolerance=0.02)
