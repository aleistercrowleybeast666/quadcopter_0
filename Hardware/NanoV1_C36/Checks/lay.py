"""Rebuild the expected pad table from the C36 parts, packages and placement CSV."""
import csv
import hashlib
import json
from pathlib import Path

root = Path(__file__).resolve().parents[1]
parts, fp, pose = {}, {}, {}
for stem in ("mcu", "power", "sensors", "support"):
    spec = json.loads((root / (stem + ".json")).read_bytes())
    for part in spec["parts"]:
        assert part["ref"] not in parts
        parts[part["ref"]] = part
    fp.update(spec["packages"])
with (root / "BOM.csv").open(encoding="utf-8-sig", newline="") as stream:
    for row in csv.DictReader(stream):
        ref = row["Ref"]
        part = parts[ref]
        assert part["package"] == row["Footprint"]
        assert part["value"] == row["Value"]
        assert part.get('lcsc', '') == row['LCSC_candidate']
        assert row["Pins_in_order"].split() == [n or "NC" for n in part["pins"]]
        layer = 1 if row["Side"] == "Top" else 2
        angle = (int(row["Angle_CAD_deg"]) - (180 if layer == 2 else 0)) % 360
        pose[ref] = (float(row["X_mm"]), float(row["Y_mm"]), angle, layer)
assert parts.keys() == pose.keys()

def uid(txt):
    return hashlib.sha256(("NanoV1C36/" + txt).encode()).hexdigest()[:16]


def geometry():
    pads = []
    for ref, (x, y, angle, layer) in pose.items():
        part = parts[ref]
        footprint = fp[part["package"]]
        pins = zip(footprint["pads"], part["pins"], strict=True)
        for number, ((u, v, width, height, *drill), net) in enumerate(pins, 1):
            # Package table uses the component top view, unlike the CAD file's Y mirror.
            if layer == 2:
                u = -u
            for _ in range(angle // 90):
                u, v = -v, u
                width, height = height, width
            kind = "ellipse" if drill and number > 1 and width == height else "rect"
            pads.append([net or "", 12 if drill else layer, round(x + u, 5),
                         round(y + v, 5), width, height, kind, ref, number])
    return pads
