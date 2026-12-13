"""Static C36 checks, executed by FreeCADCmd from Hardware/Airframe.

Use the documented command so board.py sees its own source directory.
Only existing frame solids and the alternative service cap are checked.
"""
import csv
import json
import math
import sys
from pathlib import Path

import FreeCAD as App

airframe = Path.cwd()
sys.path.insert(0, str(airframe))
import board as b

root = airframe.parent / "NanoV1_C36"
b.layout = json.loads((root / "envelopes.json").read_bytes())
with (root / "BOM.csv").open(encoding="utf-8-sig", newline="") as stream:
    rows = {row["Ref"]: row for row in csv.DictReader(stream)}
if rows.keys() != b.layout.keys():
    raise ValueError("Re-export C36 component envelopes")
for ref, row in rows.items():
    x, y, angle, side = b.layout[ref]["pose"]
    if (x != float(row["X_mm"]) or y != float(row["Y_mm"]) or
            (angle + 180 * (side == 2)) % 360 != int(row["Angle_CAD_deg"]) or
            row["Side"] != ("Top" if side == 1 else "Bottom")):
        raise ValueError("Outdated C36 position for " + ref)

b.BOARD = 36.0
b.MOTOR_X, b.MOTOR_Y = b.layout["J12"]["pose"][:2]
b.DEBUG_Y = b.layout["J1"]["pose"][1]
b.BAT_Y = b.layout["J10"]["pose"][1]
b.BAT_WIDTH = 5.9
pcb, zones = b.reference()
zones["J4_AUX_Leads"] = b.box(7.7, -19.5, b.PCB, 7.6, 9, 6)
zones["FPV_Leads"] = b.box(18.6, 0, b.PCB, 8, 8, 6)
env = {"PCB": pcb, **{r: b.component(r) for r in b.layout}, **zones}


def check_frame(base, variant):
    path = Path(base) / variant / ("NanoV1_" + variant + ".FCStd")
    doc = App.openDocument(str(path.resolve(strict=True)))
    try:
        parts = {p.Name: p.Shape for p in doc.Airframe.Group}
        if set(parts) != {"Chassis", "Canopy", "Skid", "Guard1", "Guard2", "Guard3", "Guard4"}:
            raise ValueError("Unexpected airframe assembly")
        parts["ServiceCap"] = b.cap()
        tested, hits = 0, []
        for key, body in parts.items():
            for name, shape in env.items():
                # Inspection access with guards removed and the service cap fitted.
                if key.startswith("Guard") and name in ("SWD_Plug", "UART_Plug", "J3_USB_Leads"):
                    continue
                if key == "Canopy" and name == "J3_USB_Leads":
                    continue
                tested += 1
                if body.BoundBox.intersect(shape.BoundBox):
                    volume = body.common(shape).Volume
                    if not math.isfinite(volume) or volume > 1e-5:
                        hits.append([key, name, round(volume, 5)])
        return dict(bodies=list(parts), envelopes=len(env), pairs=tested, intersections_mm3=hits)
    finally:
        App.closeDocument(doc.Name)


def run(base):
    result = {v: check_frame(base, v) for v in ("X82", "X72")}
    print(json.dumps(result, indent=2))
    if any(case["intersections_mm3"] for case in result.values()):
        raise ValueError("C36 frame interference")
    print("C36_FIT_OK")
