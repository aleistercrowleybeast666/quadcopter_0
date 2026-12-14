"""Inspect saved GND and supply polygons in mm. This is a geometric screen only."""
from collections import defaultdict
from math import dist, fsum

from shapely import LineString, Point, union_all

import fill


def inspect(data, records, clocks):
    planes = defaultdict(list)
    for _, layer, poly, key in fill.geometry(records):
        if key.startswith('POURED:'):
            planes[layer].append(poly)
    if not all(planes[layer] for layer in (1, 2, 15, 16)):
        raise ValueError('Missing pour polygons')
    main = max(planes[15], key=lambda p: p.area)
    ground = [(x, y) for n, x, y, *_ in data['vias'] if n == 'GND']
    pins = [(x, y) for n, layer, x, y, *_ in data['pads'] if n == 'GND' and layer == 12]
    if not ground:
        raise ValueError("Missing ground vias")
    tracks = defaultdict(list)
    for net, layer, x, y, u, v, *_ in data['tracks']:
        tracks[net, layer].append(LineString(((x, y), (u, v))))
    traces = {}
    for net in clocks:
        top = tracks[net, 1]
        traces[net] = {
            'length_mm': round(fsum(t.length for (n, _), group in tracks.items()
                                    if n == net for t in group), 4),
            'vias': sum(n == net for n, *_ in data['vias']),
            'top_mm': round(fsum(t.length for t in top), 4),
            'top_outside_main_L2_mm': round(fsum(t.difference(main).length for t in top), 4),
        }

    # A via distance indicates where closer stitching may help. It cannot
    # identify the actual AC path, especially for L4 adjacent to a power plane.
    nearby = [min(dist((x, y), via) for via in ground + pins)
              for n, x, y, *_ in data['vias'] if n.startswith(('SPI', 'RF_', 'USB_', 'IMU_'))]
    plane = union_all(planes[16])
    core = plane.buffer(-.4)
    return dict(
        L2_pieces=len(planes[15]), L2_main_mm2=round(main.area, 2),
        L2_explicit_traces=sum(len(g) for (n, l), g in tracks.items() if l == 15),
        ground_vias=len(ground),
        ground_vias_outside_L2=sum(not main.covers(Point(v)) for v in ground),
        L3_pieces=len(planes[16]), L3_pour_mm2=round(plane.area, 2),
        L3_largest_connected_area_after_0p4mm_inset_mm2=round(
            max((p.area for p in getattr(core, 'geoms', [core])), default=0), 2),
        L3_routed_mm=round(fsum(t.length for (n, l), g in tracks.items() if l == 16
                                for t in g), 2),
        bus_via_count=len(nearby),
        bus_nearest_ground_mean_mm=round(fsum(nearby)/len(nearby), 3) if nearby else None,
        bus_nearest_ground_max_mm=round(max(nearby), 3) if nearby else None,
        traces=traces)


def check(result):
    if (result['L2_pieces'] != 1 or result['L2_explicit_traces']
            or result['ground_vias_outside_L2'] or result['L3_pieces'] != 1):
        raise ValueError('Split plane, off-plane GND via or L2 routing')
    for signal, trace in result['traces'].items():
        if (not trace['top_mm'] or trace['vias'] or trace['length_mm'] != trace['top_mm']
                or trace['top_outside_main_L2_mm']):
            raise ValueError(f'Check top path and L2 under {signal}')
