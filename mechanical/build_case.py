"""Enclosure for ServoHub-8 rev 1.1 (FreeCAD 1.1, run with freecadcmd).

Coordinates follow KiCad's STEP export: X to the right, Y = minus the KiCad Y value,
PCB underside at Z = 0. The fit check uses the exported board with its component
models, plus simple blocks for parts that have no 3D model in the KiCad library.
"""
import json, os
import FreeCAD, Part, MeshPart

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
V = FreeCAD.Vector
PCB_T, GAP, WALL, FLOOR, ROOF = 1.6, 0.5, 2.0, 2.0, 2.0
STANDOFF = 5.0            # space under the PCB for solder joints
INSERT_D, INSERT_H = 4.0, 6.2   # M3 heat-set insert, 6 mm long
SPLIT = 3.0               # lid starts this far above the PCB underside
NAME, W, H, CAVITY = "ServoHub-8", 80, 52, 11.5
HOLES = [(4, 4), (76, 4), (4, 48), (76, 48)]
SCREW_SEAT, SCREW_LEN = 6.0, 12
EARS = [(-12, -1.5, 21.5, 29.5), (-12, -1.5, 42.5, 50.5), (81.5, 92, 8, 19), (81.5, 92, 33, 44)]
OPENINGS = [(-9, 1, 30.2, 41.8, 0.6, 6.6),           # USB-C plug
            (-9, 11.9, 6.6, 19.1, 0.4, 40),           # battery terminal: wires from the side, screws from above
            (19.8, 60.2, 39.6, 60, 1.5, 40)]          # servo plugs
OPENINGS += [(x, x + 2, 5, 17, PCB_T + CAVITY - 1, 40) for x in (22, 26, 30, 34, 38, 42)]   # air slots over the converter
ROUND = [(69.0, 24.0, 7.4), (73.6, 12.0, 3.0), (71.0, 30.4, 3.0)]               # E-STOP plunger, two LEDs
BLOCKS = [(-0.6, 6.7, 31.5, 40.5, 1.6, 4.9), (27.2, 35.2, 6.5, 14.5, 1.6, 5.8)]
OPENINGS += [(46.6, 65.4, -0.45, 1.2, 1.5, 6)]              # radio module
BLOCK_CYL = []
EXTRA = lambda cyl: {"Plunger": cyl(69, 24, 10.0, 6.6, 8.6).fuse(cyl(69, 24, 6.8, 8.6, ZR + ROOF + 2.5)).fuse(cyl(69, 24, 3.4, PLUNGER_TIP, 6.6))}
PLUNGER_TIP = 5.3

X0, X1, Y0, Y1 = -GAP - WALL, W + GAP + WALL, -H - GAP - WALL, GAP + WALL
ZB, ZR = -STANDOFF - FLOOR, PCB_T + CAVITY      # underside of the case, underside of the roof


def box(x0, x1, ky0, ky1, z0, z1):
    """Block given with KiCad Y values (Y grows downwards)."""
    return Part.makeBox(x1 - x0, ky1 - ky0, z1 - z0, V(x0, -ky1, z0))


def cyl(x, ky, d, z0, z1):
    return Part.makeCylinder(d / 2, z1 - z0, V(x, -ky, z0))


def shell(z0, z1, inner0, inner1):
    b = Part.makeBox(X1 - X0, Y1 - Y0, z1 - z0, V(X0, Y0, z0))
    b = b.makeFillet(3.0, [e for e in b.Edges if e.Length > 0 and abs(e.tangentAt(e.FirstParameter).z) > 0.99])
    return b.cut(box(-GAP, W + GAP, -GAP, H + GAP, inner0, inner1))


def base():
    s = shell(ZB, SPLIT, ZB + FLOOR, SPLIT + 1)
    for x, y in HOLES:
        s = s.fuse(cyl(x, y, 8.0, ZB + 0.5, 0)).cut(cyl(x, y, INSERT_D, -INSERT_H, 0.1))
    for x0, x1, y0, y1 in EARS:
        s = s.fuse(box(x0, x1, y0, y1, ZB, ZB + 4)).cut(cyl(*ear_hole(x0, x1, y0, y1), 3.4, ZB - 1, ZB + 5))
    return cut_openings(s).removeSplitter()


def ear_hole(x0, x1, y0, y1):
    return (x0 + 4.2 if x0 < 0 else x1 - 4.2, (y0 + y1) / 2)


def lid():
    s = shell(SPLIT + 0.1, ZR + ROOF, SPLIT - 1, ZR)
    ring = lambda out, z0, z1: box(-out, W + out, -out, H + out, z0, z1).cut(box(1.0, W - 1.0, 1.0, H - 1.0, z0 - 1, z1 + 1))
    s = s.fuse(ring(GAP + 0.5, SPLIT + 0.1, SPLIT + 1.6)).fuse(ring(GAP - 0.15, SPLIT - 1.2, SPLIT + 0.1))   # locating lip
    for x, y in HOLES:
        s = s.fuse(cyl(x, y, 9.2, PCB_T + 0.05, SPLIT + 0.1).common(box(-GAP + 0.15, W + GAP - 0.15, -GAP + 0.15, H + GAP - 0.15, 0, 9))).fuse(cyl(x, y, 9.2, SPLIT + 0.1, ZR + 0.5))
    for x, y in HOLES:
        s = s.cut(cyl(x, y, 3.4, 0, ZR + ROOF + 1)).cut(cyl(x, y, 6.2, SCREW_SEAT, ZR + ROOF + 1))
    return cut_openings(s).removeSplitter()


def cut_openings(s):
    for c in OPENINGS:
        s = s.cut(box(*c))
    for x, y, d in ROUND:
        s = s.cut(cyl(x, y, d, PCB_T + 1, ZR + ROOF + 1))
    return s


def main():
    out = os.path.join(ROOT, "mechanical")
    os.makedirs(out + "/step", exist_ok=True); os.makedirs(out + "/stl", exist_ok=True)
    parts = {"Base": base(), "Lid": lid(), **EXTRA(cyl)}
    board = Part.Shape(); board.read(os.path.join(ROOT, "hardware", NAME + ".step"))
    solids = list(board.Solids) + [box(*b) for b in BLOCKS] + [cyl(*c) for c in BLOCK_CYL]
    clash = []
    for n, p in parts.items():
        assert p.isValid() and len(p.Solids) == 1, (n, p.isValid(), len(p.Solids))
        for q in solids:
            if p.BoundBox.intersect(q.BoundBox):
                v = p.common(q).Volume
                if v > 0.01:
                    b = q.BoundBox; clash.append([n, round(v, 2), [round(t, 1) for t in (b.XMin, b.XMax, -b.YMax, -b.YMin, b.ZMin, b.ZMax)]])
    names = list(parts)
    for i, a in enumerate(names):
        for b in names[:i]:
            v = parts[a].common(parts[b]).Volume
            if v > 0.01: clash.append([a, b, round(v, 2)])
    for n, p in parts.items():
        p.exportStep(f"{out}/step/{NAME}_{n}.step")
        MeshPart.meshFromShape(Shape=p, LinearDeflection=0.05, AngularDeflection=0.3, Relative=False).write(f"{out}/stl/{NAME}_{n}.stl")
    Part.makeCompound(list(parts.values()) + solids).exportStep(f"{out}/step/{NAME}_Assembly.step")
    rep = {"project": NAME, "rev": "1.1", "outer_mm": [round(X1 - X0, 1), round(Y1 - Y0, 1), round(ZR + ROOF - ZB, 1)],
           "checked_against": "hardware/%s.step with component models" % NAME, "solids_checked": len(solids), "clashes": clash, "fit_pass": not clash,
           "screw": "M3 x %d socket head, seat to insert bottom %.1f mm" % (SCREW_LEN, SCREW_SEAT + INSERT_H),
           "volume_cm3": {n: round(p.Volume / 1000, 2) for n, p in parts.items()}}
    json.dump(rep, open(out + "/fit_report.json", "w"), indent=2)
    print("FIT", json.dumps(rep))


main()
