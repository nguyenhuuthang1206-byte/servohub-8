"""
ServoHub-8: Parametric 2-Piece Robotics Chassis-Mount Enclosure (FreeCAD 1.1)
Fits the 80.0 x 52.0 x 1.6 mm ServoHub-8 KiCad 10 PCB with:
  - 4x external M3 robot-chassis mounting ears (102 x 59 mm outer span)
  - 4x internal M3 brass heat-set insert standoffs (Ø4.0 x 5.5 mm)
  - Rear XT30/Terminal & USB-C cutouts + South 8-channel servo header bay
  - Top protective shroud with buck-inductor cooling vents & E-Stop button access
"""
import json
import os
import FreeCAD
import Part

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
STEP_DIR = os.path.join(ROOT, "mechanical", "step")
STL_DIR = os.path.join(ROOT, "mechanical", "stl")
os.makedirs(STEP_DIR, exist_ok=True)
os.makedirs(STL_DIR, exist_ok=True)

PCB_W, PCB_H, PCB_T = 80.0, 52.0, 1.6
CLEAR = 0.5
WALL = 3.0
X0, Y0 = -(WALL + CLEAR), -(WALL + CLEAR)
OW, OH = PCB_W + 2 * (WALL + CLEAR), PCB_H + 2 * (WALL + CLEAR)  # 87.0 x 59.0 mm
HOLES = [(4.0, 4.0), (76.0, 4.0), (4.0, 48.0), (76.0, 48.0)]


def _cyl_z(x, y, z0, r, h):
    return Part.makeCylinder(r, h, FreeCAD.Vector(x, y, z0), FreeCAD.Vector(0, 0, 1))


def _fillet_z(shp, r):
    edges = [
        e for e in shp.Edges
        if len(e.Vertexes) == 2
        and abs(e.Vertexes[0].Point.x - e.Vertexes[1].Point.x) < 1e-3
        and abs(e.Vertexes[0].Point.y - e.Vertexes[1].Point.y) < 1e-3
        and abs(e.Vertexes[0].Point.z - e.Vertexes[1].Point.z) > 2.0 * r
    ]
    try:
        return shp.makeFillet(r, edges) if edges else shp
    except Exception:
        return shp


def build_chassis_tray() -> Part.Shape:
    outer = _fillet_z(Part.makeBox(OW, OH, 11.0, FreeCAD.Vector(X0, Y0, 0.0)), 3.5)
    cavity = Part.makeBox(PCB_W + 2 * CLEAR, PCB_H + 2 * CLEAR, 9.5, FreeCAD.Vector(-CLEAR, -CLEAR, 2.5))
    tray = outer.cut(cavity)

    # 4x external robot-chassis mounting ears (West & East wings, 4mm thick, M3 thru-holes)
    for ex, hx in ((X0 - 9.0, X0 - 4.8), (X0 + OW - 1.0, X0 + OW + 4.8)):
        for ey in (4.0, 38.0):
            ear = Part.makeBox(10.0, 11.0, 4.0, FreeCAD.Vector(ex, ey, 0.0))
            tray = tray.fuse(ear)
            tray = tray.cut(_cyl_z(hx, ey + 5.5, -0.5, 1.7, 5.0))

    # 4x M3 heat-set standoffs (top at Z=5.8, 0.2mm below PCB Z=6.0)
    for mx, my in HOLES:
        tray = tray.fuse(_cyl_z(mx, my, 2.0, 3.8, 3.8))
        tray = tray.cut(_cyl_z(mx, my, 0.4, 2.0, 5.6))

    # West cutouts: 2S-3S Power Terminal (Y=6..16) & USB-C (Y=31..41)
    tray = tray.cut(Part.makeBox(6.0, 12.0, 7.0, FreeCAD.Vector(X0 - 1.0, 5.0, 5.0)))
    tray = tray.cut(Part.makeBox(6.0, 11.0, 6.5, FreeCAD.Vector(X0 - 1.0, 30.5, 5.5)))
    return tray


def build_protective_shroud() -> Part.Shape:
    z0 = 11.2  # 0.2mm seam gap for clean 0.0mm^3 boolean check
    outer = _fillet_z(Part.makeBox(OW, OH, 10.8, FreeCAD.Vector(X0, Y0, z0)), 3.5)
    inner = Part.makeBox(PCB_W + 2 * CLEAR, PCB_H + 2 * CLEAR, 8.6, FreeCAD.Vector(-CLEAR, -CLEAR, z0 - 0.2))
    shroud = outer.cut(inner)

    # South 8-channel servo header access bay (X=18..62, Y=38..52)
    shroud = shroud.cut(Part.makeBox(44.0, 14.0, 4.0, FreeCAD.Vector(18.0, 38.0, z0 + 7.5)))

    # Cooling slots over TPS54302 5V/3A buck inductor & INA219 shunt (X=14..42, Y=6..18)
    for sx in (16.0, 21.0, 26.0, 31.0, 36.0):
        shroud = shroud.cut(Part.makeBox(2.2, 12.0, 4.0, FreeCAD.Vector(sx, 6.0, z0 + 7.5)))

    # E-Stop pushbutton access hole (SW1 at X=68, Y=24) + 2x LED light holes
    shroud = shroud.cut(_cyl_z(68.0, 24.0, z0 + 7.0, 3.2, 5.0))
    shroud = shroud.cut(_cyl_z(70.0, 6.0, z0 + 7.0, 1.6, 5.0))
    shroud = shroud.cut(_cyl_z(70.0, 30.0, z0 + 7.0, 1.6, 5.0))

    # 4x M3 clearance holes + counterbores
    for mx, my in HOLES:
        shroud = shroud.cut(_cyl_z(mx, my, z0 + 6.0, 1.7, 6.0))
        shroud = shroud.cut(_cyl_z(mx, my, z0 + 8.8, 3.1, 3.0))
    return shroud


def main() -> None:
    parts = {
        "01_Chassis_Tray": build_chassis_tray(),
        "02_Protective_Shroud": build_protective_shroud(),
    }
    ref_pcb = Part.makeBox(PCB_W, PCB_H, PCB_T, FreeCAD.Vector(0.0, 0.0, 6.0))
    metrics = {}
    for name, shp in parts.items():
        shp.exportStep(os.path.join(STEP_DIR, f"ServoHub-8_{name}.step"))
        shp.exportStl(os.path.join(STL_DIR, f"ServoHub-8_{name}.stl"))
        bb = shp.BoundBox
        metrics[name] = {
            "volume_cm3": round(shp.Volume / 1000.0, 2),
            "bbox_mm": [round(bb.XLength, 2), round(bb.YLength, 2), round(bb.ZLength, 2)],
            "valid": bool(shp.isValid()),
        }

    all_b = {**parts, "Ref_PCB_80x52": ref_pcb}
    Part.makeCompound(list(all_b.values())).exportStep(os.path.join(STEP_DIR, "ServoHub-8_Assembly.step"))

    names = list(all_b.keys())
    collisions, max_v = [], 0.0
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            s1, s2 = all_b[names[i]], all_b[names[j]]
            if not s1.BoundBox.intersect(s2.BoundBox):
                continue
            v = round(s1.common(s2).Volume, 4)
            max_v = max(max_v, v)
            if v > 0.001:
                collisions.append({"pair": [names[i], names[j]], "volume_mm3": v})

    rep = {
        "project": "ServoHub-8",
        "cad_engine": f"FreeCAD {'.'.join(FreeCAD.Version()[:3])}",
        "max_interference_mm3": max_v,
        "collisions": collisions,
        "fit_pass": len(collisions) == 0,
        "total_enclosure_cm3": round(sum(m["volume_cm3"] for m in metrics.values()), 2),
        "parts": metrics,
    }
    with open(os.path.join(ROOT, "mechanical", "fit_report.json"), "w", encoding="utf-8") as f:
        json.dump(rep, f, indent=2)
    print("SERVOHUB_CAD_OK", json.dumps({"fit_pass": rep["fit_pass"], "max_interference_mm3": max_v, "vol_cm3": rep["total_enclosure_cm3"]}))


if __name__ in ("__main__", "build_servohub_case"):
    main()
