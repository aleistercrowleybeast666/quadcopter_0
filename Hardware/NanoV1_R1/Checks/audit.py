"""Check board clearance, teardrops and connectivity in the R1 archive."""
from collections import Counter, defaultdict
from dataclasses import dataclass

from shapely import LineString, Point, STRtree, box
from shapely.affinity import scale
from shapely.ops import nearest_points

LAYERS = (1, 2, 15, 16)
EPS = 1e-6


@dataclass
class Feature:
    kind: str
    key: str
    net: str
    layers: tuple
    geom: object
    radius: float
    name: str
    drill: float = 0.
    width: float = 0.


def _pieces(shape):
    if shape.is_empty:
        return
    if shape.geom_type == "Polygon":
        yield shape
    elif hasattr(shape, "geoms"):
        for part in shape.geoms:
            yield from _pieces(part)
    else:
        raise ValueError(f"Unexpected copper geometry {shape.geom_type}")


def _features(data, records):
    for net, layer, x, y, w, h, shape, ref, number in data["pads"]:
        name = f"{ref}.{number}"
        key = data["ids"][ref] + "e" + str(number)
        layers = LAYERS if layer == 12 else (layer,)
        radius = 0.
        if shape.lower() == "rect":
            geom = box(x-w/2, y-h/2, x+w/2, y+h/2)
        elif shape.lower() == "ellipse":
            geom = Point(x, y)
            if w == h:
                radius = w / 2
            else:
                geom = scale(geom.buffer(1, quad_segs=128), w/2, h/2)
        else:
            raise ValueError(f"Unknown pad shape {shape} at {name}")
        yield Feature("pad", key, net or "NC@" + name, layers, geom, radius,
                      name, width=min(w, h))
    for net, layer, x1, y1, x2, y2, width, key in data["tracks"]:
        line = LineString([(x1, y1), (x2, y2)])
        yield Feature("track", key, net, (layer,), line, width/2, key, width=width)
    for net, x, y, diameter, drill, key in data["vias"]:
        yield Feature("via", key, net, LAYERS, Point(x, y), diameter/2, key,
                      drill, diameter)
    if records:
        from fill import geometry
        for net, layer, geom, key in geometry(records):
            for i, polygon in enumerate(_pieces(geom)):
                yield Feature("fill", key, net, (layer,), polygon, 0., f"{key}:{i}")


def audit(data, records):
    """Return the complete machine-readable inspection, without writing files."""
    records = list(records)
    errors, warnings = [], []
    items = list(_features(data, records))
    roots = list(range(len(items)))
    counts = Counter(f.kind for f in items)
    ep_vias = set(data.get("ep_via_exceptions", []))
    exceptions = set()
    index, connections = {}, defaultdict(list)
    minima, candidates, actual = {}, set(), set()
    layer_items = defaultdict(list)
    outline = box(-17, -17, 17, 17).buffer(2, quad_segs=256)
    centers = [Point(x, y) for x in (-15.25, 15.25) for y in (-15.25, 15.25)]

    def root(i):
        while roots[i] != i:
            roots[i] = roots[roots[i]]
            i = roots[i]
        return i

    def issue(code, f, other=None, **values):
        obj = {"issue": code, "net": f.net, "object": f.name}
        if other is not None:
            obj.update(net2=other.net, object2=other.name)
            p, q = nearest_points(f.geom, other.geom)
            obj["xy"] = [round((p.x+q.x)/2, 5), round((p.y+q.y)/2, 5)]
        errors.append(dict(obj, **values))

    for i, f in enumerate(items):
        if not f.net or not f.geom.is_valid or f.geom.is_empty:
            issue("invalid_feature", f)
        if f.kind != "fill":
            if f.key in index:
                issue("duplicate_id", f, items[index[f.key]])
            index[f.key] = i
            if f.width <= 0 or (f.kind == "via" and not 0 < f.drill < f.width):
                issue("invalid_size", f)
        if f.kind == "track" and f.geom.length < EPS:
            issue("zero_length", f)
        if not outline.covers(f.geom) or outline.boundary.distance(f.geom)+EPS < f.radius:
            issue("outside_outline", f)
        for hole in centers:
            d = hole.distance(f.geom)-f.radius
            if d < 2.45-EPS:
                issue("mount_keepout", f, hole=[hole.x, hole.y], mm=round(d, 6))
        for layer in f.layers:
            if layer not in LAYERS:
                issue("invalid_layer", f, layer=layer)
            layer_items[layer].append(i)

    seen = set()
    for layer, numbers in layer_items.items():
        # Distance from exact line/point skeletons minus the two radii gives
        # circular pads and round-ended copper traces without polygon bias.
        tree = STRtree([items[i].geom for i in numbers])
        maximum = max(items[i].radius for i in numbers)
        for i in numbers:
            a = items[i]
            nearby = tree.query(a.geom, predicate="dwithin",
                                distance=a.radius + maximum + .30)
            for pos in nearby:
                j = numbers[pos]
                if j <= i or (i, j) in seen:
                    continue
                seen.add((i, j))
                b = items[j]
                distance = a.geom.distance(b.geom)
                gap = distance - a.radius - b.radius
                kinds = {a.kind, b.kind}
                if kinds == {"via", "pad"}:
                    via, pad = (a, b) if a.kind == "via" else (b, a)
                    hole_gap = distance - via.drill/2 - pad.radius
                    if hole_gap <= EPS:
                        if (via.key in ep_vias and via.net == pad.net == "GND" and
                            pad.name == "U1.49" and pad.geom.contains(via.geom) and
                            pad.geom.boundary.distance(via.geom) > via.radius):
                            exceptions.add(via.key)
                            warnings.append({"issue":"ep_filled_via_required",
                                             "via":via.key, "pad":pad.name})
                        else:
                            issue("via_drill_on_pad", via, pad, mm=round(hole_gap, 6))
                if kinds == {"via"} and distance <= (a.drill+b.drill)/2+EPS:
                    issue("overlap_drills", a, b)
                if a.net != b.net:
                    required = .15 if kinds == {"via", "pad"} else .13
                    kind = "/".join(sorted((a.kind, b.kind)))
                    minima[kind] = min(minima.get(kind, float("inf")), gap)
                    if gap < required-EPS:
                        issue("short" if gap <= EPS else "clearance", a, b,
                              layer=layer, mm=round(max(0., gap), 6), required=required)
                    continue
                if gap > EPS:
                    continue
                roots[root(j)] = root(i)
                if kinds in ({"track", "pad"}, {"track", "via"}):
                    track, end = (a, b) if a.kind == "track" else (b, a)
                    if track.width < end.width - EPS and any(
                        Point(pt).distance(end.geom) <= end.radius + EPS
                        for pt in track.geom.coords
                    ):
                        candidates.add((track.key, end.key))

    # A plated part is represented by the same feature on every copper layer.
    # Compare terminal-bearing islands, and list any isolated copper separately.
    by_net = defaultdict(lambda: defaultdict(list))
    for i, f in enumerate(items):
        connections[root(i)].append(f)
        if f.kind == "pad" and not f.net.startswith("NC@"):
            by_net[f.net][root(i)].append(f.name)
    for net, groups in sorted(by_net.items()):
        if len(groups) > 1:
            errors.append({"issue":"open", "net": net,
                           "islands": sorted(sorted(v) for v in groups.values())})
        elif sum(map(len, groups.values())) < 2:
            warnings.append({"issue":"single_pad", "net":net})
    for island in connections.values():
        if not any(f.kind == "pad" for f in island):
            warnings.append({"issue":"orphan_copper", "net":island[0].net,
                             "objects":[f.name for f in island]})

    for key in sorted(ep_vias - exceptions):
        errors.append({"issue":"unused_ep_via_exception", "via":key})
    tips = {f.key:f for f in items if f.kind == "fill" and f.key.startswith("TEARDROP:")}
    for kind, key, value in records:
        if kind != "TEARDROP":
            continue
        refs = value.get("refs", [])
        if len(refs) != 2 or any(ref not in index for ref in refs):
            errors.append({"issue":"unknown_teardrop_refs", "id":key, "refs":refs})
            continue
        a, b = [items[index[r]] for r in refs]
        if b.kind == "track":
            a, b = b, a
        tip = tips.get("TEARDROP:" + key)
        if (a.kind != "track" or b.kind not in ("pad","via") or
            a.net != b.net or a.net != value.get("netName", a.net) or
            value.get("layerId") not in a.layers or value.get("layerId") not in b.layers or
            tip is None or a.geom.distance(tip.geom) > a.radius + EPS or
            b.geom.distance(tip.geom) > b.radius + EPS or
            a.geom.distance(b.geom) > a.radius + b.radius + EPS):
            issue("bad_teardrop_refs", a, b, id=key)
        if (a.key, b.key) in actual:
            issue("duplicate_teardrop_refs", a, b, id=key)
        actual.add((a.key, b.key))
    missing = sorted(candidates - actual)
    return {"stats":{**counts, "nets":len(by_net), "teardrop_pairs":len(actual),
                     "uncovered_candidates":len(missing), "records":len(records),
                     "nearby_gap_mm":{k:round(max(0.,v),6) for k,v in sorted(minima.items())},
                     "errors":dict(Counter(v["issue"] for v in errors)),
                     "warnings":dict(Counter(v["issue"] for v in warnings))},
            "errors":errors, "warnings":warnings, "teardrop_candidates_without_refs":missing}
