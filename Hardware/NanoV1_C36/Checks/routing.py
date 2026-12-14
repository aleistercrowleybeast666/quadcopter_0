"""Audit copper centerlines by net and layer. All distances are in mm."""
from collections import Counter, defaultdict
from itertools import combinations
import math

from shapely import LineString, union_all

EPS = 0.000005  # Pro mil conversion and mirrored pad roundoff only


def _xy(x, y):
    return round(x, 6), round(y, 6)


def _inside(point, center, w, h, shape):
    x, y = (abs(a-b) for a, b in zip(point, center))
    if shape == 'rect':
        return x <= w/2+EPS and y <= h/2+EPS
    return (x/(w/2+EPS))**2 + (y/(h/2+EPS))**2 <= 1


def _graph(lines, vias):
    # Node overlaps, T taps and crossings, including taps in a long line.
    # A layer transition is a terminal here, not a turn.
    tree = union_all(lines, grid_size=0.000001)
    adj = defaultdict(set)
    for part in getattr(tree, 'geoms', [tree]):
        for a, b in zip(part.coords, list(part.coords)[1:]):
            if math.dist(a, b) < EPS:
                continue
            segment = LineString([a, b])
            cuts = [p for p in vias if math.dist(a, p) + math.dist(b, p)
                    < segment.length + 1e-10 and min(math.dist(a, p), math.dist(b, p)) > EPS]
            path = [a] + sorted(cuts, key=lambda p: math.dist(a, p)) + [b]
            for u, v in zip(path, path[1:]):
                adj[u].add(v)
                adj[v].add(u)
    return adj


def inspect(data):
    groups = defaultdict(list)
    stats = Counter(dict(off_grid=0, bends45=0, bends90=0, bends135=0,
                         branches=0, right_angle_branches=0, acute_branches=0,
                         exposed_acute_branches=0, pad_ends=0, centered_ends=0,
                         pad_exits=0, centered_exits=0, free_ends=0))
    for net, layer, x, y, u, v, _, key in data['tracks']:
        a, b = _xy(x, y), _xy(u, v)
        dx, dy = abs(u-x), abs(v-y)
        if max(dx, dy) < EPS:
            raise ValueError(f'Zero length line {key}')
        if min(dx, dy, abs(dx-dy)) > EPS:
            stats['off_grid'] += 1
        groups[net, layer].append(LineString([a, b]))

    for (net, layer), lines in groups.items():
        pads = [(_xy(x, y), w, h, shape) for name, side, x, y, w, h, shape, *_ in data['pads']
                if name == net and side in (layer, 12)]
        vias = {_xy(x, y): dia/2 for name, x, y, dia, *_ in data['vias'] if name == net}
        for a, neighbors in _graph(lines, vias).items():
            on_via = any(math.dist(a, p) <= radius+EPS for p, radius in vias.items())
            on_pad = [p[0] for p in pads if _inside(a, *p)]
            rays = [round(4*math.atan2(y-a[1], x-a[0])/math.pi) % 8 for x, y in neighbors]
            gaps = [min((i-j) % 8, (j-i) % 8) for i, j in combinations(rays, 2)]
            if len(rays) == 1 and not on_via:
                if on_pad:
                    stats['pad_ends'] += 1
                    stats['centered_ends'] += any(math.dist(a, p) <= EPS for p in on_pad)
                else:
                    stats['free_ends'] += 1
            elif len(rays) == 2 and 0 < gaps[0] < 4:
                stats[f'bends{(4-gaps[0])*45}'] += 1
            elif len(rays) > 2:
                stats['branches'] += 1
                stats['right_angle_branches'] += 2 in gaps
                if 1 in gaps:
                    stats['acute_branches'] += 1
                    stats['exposed_acute_branches'] += not on_pad and not on_via

        # Different metrics: a true leaf may be centered but the trace can
        # already turn inside the pad. Count each exiting LINE independently.
        for line in lines:
            a, b = line.coords
            for pad in pads:
                if _inside(a, *pad) == _inside(b, *pad):
                    continue
                stats['pad_exits'] += 1
                x, y = pad[0]
                cross = (a[0]-x)*(b[1]-a[1]) - (a[1]-y)*(b[0]-a[0])
                stats['centered_exits'] += abs(cross)/line.length <= EPS
    stats['length_mm'] = round(sum(t.length for group in groups.values() for t in group), 2)
    return dict(stats)
