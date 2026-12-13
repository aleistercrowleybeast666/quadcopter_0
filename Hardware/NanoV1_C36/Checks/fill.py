"""Decode copper from the Nano V1 C36 EDA Pro 3 project, in mm."""
import json
import math
from shapely.geometry import Polygon

_MIL = .0254
_CACHE = 10 * _MIL


def _points(path, unit):
    """Decode straight and signed-sweep ARC runs, sagitta below 0.00001 mm."""
    pts = [(path[0] * unit, path[1] * unit)]
    j = 2
    while j < len(path):
        if path[j] == 'ARC':
            sweep = math.radians(path[j+1])
            x, y = pts[-1]
            u, v = path[j+2]*unit, path[j+3]*unit
            j += 4
            if abs(sweep) > 1e-10 and math.hypot(u-x, v-y) > 1e-10:
                offset = .5 / math.tan(sweep/2)
                cx, cy = (x+u)/2 - (v-y)*offset, (y+v)/2 + (u-x)*offset
                r = math.hypot(x-cx, y-cy)
                start = math.atan2(y-cy, x-cx)
                count = max(1, math.ceil(abs(sweep) * math.sqrt(r / .00008)))
                for k in range(1, count):
                    theta = start + sweep*k/count
                    pts.append((cx + r*math.cos(theta), cy + r*math.sin(theta)))
            pts.append((u, v))
        else:
            if path[j] == 'L':
                j += 1
            pts.append((path[j]*unit, path[j+1]*unit))
            j += 2
    if math.dist(pts[0], pts[-1]) > 1e-6:
        raise ValueError('Unclosed copper ring')
    pts[-1] = pts[0]
    return pts


def geometry(records):
    """从实际写出的 (type, id, payload) 重建 (net, layer, polygon_mm, key)。"""
    records = list(records)
    parents = {i: v for t, i, v in records if t == 'POUR'}
    result = []
    seen = set()
    for typ, key, val in records:
        if typ == 'TEARDROP':
            poly = Polygon(_points(val['path'], _MIL))
            result.append((val['netName'], val['layerId'], poly, 'TEARDROP:' + key))
        elif typ == 'POURED':
            prefix, parent_id = json.loads(key)
            if prefix != 'POURED' or parent_id in seen:
                raise ValueError(f'Unexpected cache id {key}')
            seen.add(parent_id)
            parent = parents[parent_id]
            native = any('ARC' in path for q in val['pourFill'] for path in q['path'])
            expand = parent['pourType']['fineness'] * _MIL / 2 if native else 0
            for piece in val['pourFill']:
                if not piece['fill'] or piece['strokeWidth'] != 0:
                    raise ValueError('Only solid fills supported')
                shell, *holes = [_points(path, _CACHE) for path in piece['path']]
                poly = Polygon(shell, holes)
                if expand:
                    poly = poly.buffer(expand, quad_segs=64)
                result.append((parent['netName'], parent['layerId'], poly, 'POURED:' + piece['id']))
    if seen != set(parents):
        raise ValueError('Missing POURED cache')
    for _, _, poly, key in result:
        if poly.is_empty or not poly.is_valid or poly.area <= 0:
            raise ValueError(f'Invalid copper polygon {key}')
    return result
