"""Read NanoV1_C36.epro2 back from disk and check the actual saved geometry.

Run from the project root with python -B Hardware/NanoV1_C36/Checks/roundtrip.py [archive.epro2].
Strictly for the generated Pro 3 documents. No XML, cached board_data.json,
generated schematic records or recalculated pours are used as audit inputs.
"""
from collections import Counter, defaultdict
from pathlib import Path
from zipfile import ZipFile
import csv
import hashlib
import json
import math
import sys

from shapely import Point, LineString, STRtree

import audit
import routing
import return_paths
from lay import fp as packages, geometry as expected_geometry, parts, pose, uid

_MIL = .0254
_PATH = Path(__file__).resolve().parents[1] / 'NanoV1_C36.epro2'
_STACK = {1: 'TOP', 15: 'SIGNAL', 16: 'SIGNAL', 2: 'BOTTOM'}
_NETS = {1: 'GND', 15: 'GND', 16: 'VBAT', 2: 'GND'}


def _check(ok, msg):
    if not ok:
        raise ValueError(msg)


def _mm(x):
    result = float(x) * _MIL
    _check(math.isfinite(result), 'Invalid dimension')
    return result


def _same(a, b, tol=.00001):
    return len(a) == len(b) and all(abs(x-y) <= tol for x, y in zip(a, b))


def _one(docs, kind):
    _check(len(docs[kind]) == 1, f'Expected exactly one {kind}')
    return next(iter(docs[kind].items()))


def _load(path):
    docs, all_ids = defaultdict(dict), set()
    with ZipFile(path) as z:
        _check(z.testzip() is None, 'Bad archive checksum')
        json.loads(z.read('project2.json').decode('utf-8-sig'))
        files = [f for f in z.namelist() if f.lower().endswith('.epru')]
        _check(len(files) == 1, f'Expected one .epru, got {files}')
        text = z.read(files[0]).decode('utf-8-sig')
    records = None
    rows = text.split('\n')
    for n, raw in enumerate(rows, 1):
        if not raw:
            continue
        # Local 3.2 archives use "|\n" between records and permit bare EOF.
        _check(raw.endswith('|') or n == len(rows), f'Bad row termination at line {n}')
        head, payload = map(json.loads, raw.removesuffix('|').split('||', 1))
        kind = head['type']
        if kind == 'DOCHEAD':
            doc, key = payload['docType'], payload['uuid']
            _check(key not in all_ids, f'Duplicate document {key}')
            all_ids.add(key)
            records = defaultdict(dict)
            docs[doc][key] = records
        else:
            key = head['id']
            _check(records is not None and payload is not None, f'Unexpected row {n}')
            _check(key not in records[kind], f'Duplicate {kind} id {key} in {doc}')
            records[kind][key] = payload
    return docs


def _attrs(records):
    table = defaultdict(dict)
    for at in records['ATTR'].values():
        parent, k = at['parentId'], at['key']
        # A Pro 3 client save can add an "e72r0" instance of an existing
        # Designator. Only accept duplicates when their values agree.
        _check(k not in table[parent] or table[parent][k] == at['value'],
               f'Conflicting attributes {parent}/{k}')
        table[parent][k] = at['value']
    return table


def _sch(docs, board):
    sid, sch = _one(docs, 'SCH')
    _check(sch['META']['META']['board'] == board, 'SCH / BOARD mismatch')
    refs, pins = {}, {}
    _check(len(docs['SCH_PAGE']) == 5, 'Unexpected page count')
    wire_count = 0
    for page in docs['SCH_PAGE'].values():
        _check(page['META']['META']['schematic'] == sid, 'Page not in schematic')
        attrs = _attrs(page)
        lines = list(page['LINE'].values())
        groups = [v['lineGroup'] for v in lines]
        _check(Counter(groups) == Counter(page['WIRE'].keys()), 'LINE/WIRE mismatch')
        segs = [LineString([(v['startX'], v['startY']), (v['endX'], v['endY'])]) for v in lines]
        tree = STRtree(segs)
        nets = [attrs[i]['NET'] for i in groups]
        used, nc_ids = set(), set()
        for j, line in enumerate(segs):
            _check(nets[j] and line.length > 0 and
                   len(tree.query(line, predicate='intersects')) == 1,
                   f'Crossed or invalid wire {groups[j]}')
        wire_count += len(groups)
        for instance, (cid, comp) in enumerate(page['COMPONENT'].items(), 1):
            a = attrs[cid]
            ref = a['Designator']
            _check(ref in parts and ref not in refs, f'Unexpected SCH ref {ref}')
            _check(not comp['isMirror'] and not comp['rotation'], f'Unsupported SCH pose {ref}')
            dev = docs['DEVICE'][a['Device']]['META']['META']['attributes']
            _check(dev.get('Supplier Part') == parts[ref].get('lcsc') and
                   dev.get('Manufacturer Part') == parts[ref].get('mpn', parts[ref]['value']),
                   f'Wrong manufacturer part or supplier code at {ref}')
            foot = a['Footprint']
            _check(a['Device'] == uid('dev'+ref) and a['Unique ID'] == 'gge'+ref and
                   a['Symbol'] == dev['Symbol'] and dev['Footprint'] == foot and
                   foot == uid('fp'+parts[ref]['package']) and foot in docs['FOOTPRINT'],
                   f'SCH/DEVICE/FOOTPRINT mismatch {ref}')
            refs[ref] = {**a, 'channel': f"${page['META']['META']['zIndex']}I{instance}"}
            symbol = docs['SYMBOL'][a['Symbol']]
            _check(comp['partId'] in symbol['PART'], f'Undefined symbol part at {ref}')
            sa = _attrs(symbol)
            for pk, pin in symbol['PIN'].items():
                number = int(sa[pk]['Pin Number'])
                pos = Point(comp['x']+pin['x'], comp['y']+pin['y'])
                hits = tree.query(pos, predicate='intersects')
                target = cid+'-'+pk
                is_nc = attrs[target].get('NO_CONNECT') == 'yes'
                _check(len(hits) == (0 if is_nc else 1), f'Dangling or multiply driven {ref}.{number}')
                if is_nc:
                    nc_ids.add(target)
                    net = ''
                else:
                    hit = int(hits[0])
                    _check(tuple(pos.coords[0]) in segs[hit].coords,
                           f'Pin not at wire endpoint {ref}.{number}')
                    used.add(hit)
                    net = nets[hit]
                _check((ref, number) not in pins, f'Duplicate SCH pin {ref}.{number}')
                pins[ref, number] = net
        _check(len(used) == len(lines), 'Wire without an endpoint at a pin')
        _check(nc_ids == {i for i, a in attrs.items() if 'NO_CONNECT' in a}, 'Stray NO_CONNECT')
    _check(set(refs) == set(parts), 'SCH parts differ from layout')
    return refs, pins, wire_count


def _rot(x, y, angle):
    _check(angle % 90 == 0, f'Unsupported angle {angle}')
    for _ in range(int(angle % 360)//90):
        x, y = -y, x
    return x, y


def _pads(pcb, docs, refs, pin_net):
    pads = []
    ids = {}
    expected = {(p[7], p[8]): p for p in expected_geometry()}
    _check(expected.keys() == pin_net.keys(), 'Unexpected schematic pin set')
    attrs = _attrs(pcb)
    links = {}
    for key, rec in pcb['PAD_NET'].items():
        tag, cid, num, pid = json.loads(key)
        _check(tag == 'PAD_NET' and (cid,pid) not in links, f'Invalid PAD_NET {key}')
        links[cid,pid] = (int(num), rec['padNet'] or '')
    for cid, comp in pcb['COMPONENT'].items():
        a = {**comp.get('attrs', {}), **attrs[cid]}
        ref = a['Designator']
        _check(ref in refs and ref not in ids and cid == uid('pcb'+ref), f'Bad PCB ref {ref}')
        _check(a.get('Channel ID') == refs[ref]['channel'] and
               a['Unique ID'] == refs[ref]['Unique ID'] and
               a['Footprint'] == refs[ref]['Footprint'] and
               a.get('Device', refs[ref]['Device']) == refs[ref]['Device'],
               f'PCB/SCH component signature mismatch {ref}')
        ids[ref] = cid
        fp = docs['FOOTPRINT'][a['Footprint']]
        side, theta = comp['layerId'], comp['angle']
        tx, ty = _mm(comp['x']), _mm(comp['y'])
        ex, ey, ea, el = pose[ref]
        _check(_same([tx,ty], [ex,ey]) and side == el and
               (theta - ea - (180 if side == 2 else 0)) % 360 == 0, f'Wrong placement {ref}')
        for pid, pad in fp['PAD'].items():
            num = int(pad['num'])
            _check(pid == f'e{num}' and pad['layerId'] in (1,12) and
                   not any(pad.get(k) for k in ('specialPad','padOffsetX','padOffsetY',
                                                'unusedInnerLayers','relativeAngle')),
                   f'Unsupported pad geometry {ref}.{num}')
            number, net = links.pop((cid,pid))
            _check(number == num and net == pin_net[ref,num] == (expected[ref,num][0] or ''),
                   f'PCB/SCH/netlist mismatch {ref}.{num}: {net!r} vs {pin_net[ref,num]!r}')
            shape = pad['defaultPad']
            kind = shape['padType'].lower()
            _check(kind in ('rect','ellipse') and not shape.get('radius'),
                   f'Unsupported pad shape {ref}.{num}')
            is_th = pad['layerId'] == 12
            _check(bool(pad.get('hole')) == is_th and (not is_th or pad['plated']),
                   f'Unexpected plating {ref}.{num}')
            if is_th:
                _check(pad['hole']['holeType']=='ROUND' and
                       _same([_mm(pad['hole']['width'])], [packages[parts[ref]['package']]['pads'][num-1][4]]) and
                       0 < pad['hole']['width'] < min(shape['width'],shape['height']),
                       f'Invalid through-hole pad {ref}.{num}')
            x, y = _mm(pad['centerX']), _mm(pad['centerY'])
            # Bottom footprints mirror the local Y coordinate before rotation.
            x, y = _rot(x, -y if side == 2 else y, theta)
            w, h = _mm(shape['width']), _mm(shape['height'])
            angle = theta + pad['padAngle']
            _check(angle % 90 == 0, f'Non-cardinal pad {ref}.{num}')
            if angle % 180:
                w, h = h, w
            got = [net, 12 if is_th else side, tx+x, ty+y, w, h, kind, ref, num]
            exp = expected[ref,num]
            _check(got[1] == exp[1] and got[6] == exp[6] and _same(got[2:6],exp[2:6]),
                   f'Pad geometry mismatch {ref}.{num} {got} vs {exp}')
            pads.append(got)
    _check(not links and set(ids) == set(refs) and len(pads) == len(pin_net),
           'Unresolved PCB component, pad or PAD_NET')
    return pads, ids

def _physical(pcb):
    layers = {json.loads(k)[1]:v['layerType'] for k,v in pcb['LAYER'].items()
              if v['use'] and v['layerType'] in ('TOP','BOTTOM','SIGNAL','PLANE')}
    _check(layers == _STACK, f'Wrong copper layers {layers}')
    phys = {json.loads(k)[1]:v for k,v in pcb['LAYER_PHYS'].items()}
    _check(sorted(layers, key=lambda n:phys[n]['zIndex']) == list(_STACK), 'Wrong stack order')
    holes = []
    for key, p in pcb['PAD'].items():
        _check(not p['plated'] and p['hole']['holeType'] == 'ROUND' and
               p['layerId'] == 12 and not p['netName'], f'Unexpected PCB land {key}')
        x,y,d = [_mm(z) for z in (p['centerX'],p['centerY'],p['hole']['width'])]
        _check(_same([abs(x),abs(y),d],[15.25,15.25,2.2]),
               f'Unexpected mounting hole {x,y,d}')
        holes.append((round(x,4),round(y,4),round(d,4)))
    _check(len(holes) == len({h[:2] for h in holes}) == 4, 'Missing mounting hole')
    outline = [v['path'] for v in pcb['POLY'].values() if v['layerId'] == 11
               and v['polyType'] == 'BOARD_OUTLINE']
    _check(len(outline) == 1, 'Expected one closed outline on layer 11')
    expected = [-16,18,'L',16,18,'ARC',-90,18,16,'L',18,-16,'ARC',-90,16,-18,
                'L',-16,-18,'ARC',-90,-18,-16,'L',-18,16,'ARC',-90,-16,18]
    _check(len(outline[0]) == len(expected) and all(
        a == b if isinstance(b, str) or b == -90 else abs(_mm(a)-b) < .00001
        for a, b in zip(outline[0], expected)), 'Expected 36 mm square outline with R2 corners')
    for kind in ('ARC','POLY','FILL'):
        _check(not any(v['layerId'] in layers for v in pcb[kind].values()),
               f'Unsupported copper {kind} present')
    return holes


def _sourcing():
    expected = set(parts) - {'J3', 'J4', 'J100'}
    seen, codes = set(), set()
    with _PATH.with_name('LCSC_BOM.csv').open(encoding='utf-8-sig', newline='') as stream:
        for row in csv.DictReader(stream):
            refs = row['Designator'].split(',')
            code = row['LCSC Part #']
            _check(len(refs) == int(row['Quantity']), 'Wrong group quantity')
            for ref in refs:
                _check(ref in expected and ref not in seen, f'Bad purchase reference {ref}')
                part = parts[ref]
                _check(code == part.get('lcsc', '') and
                       row['Manufacturer Part'] == part.get('mpn', part['value']) and
                       row['Footprint'] == part['package'], f'Wrong purchasing data for {ref}')
                seen.add(ref)
            if code:
                codes.add(code)
    _check(seen == expected, f'Missing purchase references {expected - seen}')
    missing = sorted(ref for ref in seen if not parts[ref].get('lcsc'))
    return dict(positions=len(seen), candidate_codes=len(codes), missing=missing)


def run(path=_PATH):
    path = Path(path)
    docs = _load(path)
    board, _ = _one(docs, 'BOARD')
    _, pcb = _one(docs, 'PCB')
    _check(board == uid('board') == pcb['META']['META']['board'], 'PCB/BOARD mismatch')
    refs, pin_nets, wires = _sch(docs, board)
    pads, ids = _pads(pcb, docs, refs, pin_nets)
    power = {p[8]: p for p in pads if p[7] == 'J10'}
    _check(set(power) == {1, 2} and parts['J10']['lcsc'] == 'C173752'
           and power[1][:2] == ['GND', 12] and power[2][:2] == ['BAT_RAW', 12]
           and _same(power[1][2:4], [-1, -12.4]) and _same(power[2][2:4], [1, -12.4]),
           'Wrong PH2.0 polarity, part or pad position in top view')
    # The FreeCAD fit check consumes its own copy of the placement data.
    envelopes = json.loads(_PATH.with_name('envelopes.json').read_bytes())
    _check(envelopes.keys() == pose.keys(), 'Envelope component set mismatch')
    for ref, placement in pose.items():
        _check(_same(envelopes[ref]['pose'], placement), f'Stale mechanical pose {ref}')
    holes = _physical(pcb)
    tracks, vias, ep = [], [], []
    for key, v in pcb['LINE'].items():
        if v['layerId'] in _STACK:
            tracks.append([v['netName'],v['layerId'],
                           *[_mm(v[q]) for q in ('startX','startY','endX','endY','width')],key])
    for key, v in pcb['VIA'].items():
        _check(v['viaType'] == 'NORMAL' and not v.get('unusedInnerLayers'),
               f'Unsupported via {key}')
        x, y, dia, drill = [_mm(v[q]) for q in ('centerX','centerY','viaDiameter','holeDiameter')]
        vias.append([v['netName'],x,y,dia,drill,key])
        if v['netName'] == 'GND' and _same([abs(x), abs(y-1), dia, drill],[1.6,1.6,.45,.20]):
            ep.append(key)
    _check(bool(tracks) and bool(vias), 'Missing routed features')
    declared = {json.loads(key)[1] for key in pcb['NET']} - {''}
    actual = {n for n in pin_nets.values() if n}
    _check(actual == declared, f'Net list differences {actual ^ declared}')
    for kind in ('POUR','POURED','TEARDROP','REGION'):
        _check(bool(pcb[kind]), f'No {kind} in PCB')
    _check(len(pcb['POUR']) == 4 and
           {v['layerId']:v['netName'] for v in pcb['POUR'].values()} == _NETS,
           'Wrong copper pour assignment')
    _check(len(pcb['POURED']) == 4 and all(v['pourFill'] for v in pcb['POURED'].values()),
           'Incomplete poured cache')
    keepouts = [v for v in pcb['REGION'].values()
                if v['layerId']==12 and 'COPPER' in v['prohibitType']]
    _check(len(keepouts) >= 4, 'Missing mounting keepouts')
    # A net can still be connected after losing a teardrop. Pin the actual
    # terminal/track pairs to this revision, including net and copper layer.
    pairs = sorted((v['layerId'], v['netName'], *sorted(v['refs']))
                   for v in pcb['TEARDROP'].values())
    fingerprint = hashlib.sha256(json.dumps(pairs).encode()).hexdigest()
    _check(len(set(pairs)) == len(pairs) == 653 and
           fingerprint == '23521c14afba4d753daf8b6e938dcfaa2f7e2c70ff6577dee94f665571d17e4e',
           'C36 teardrop pair mismatch (missing, duplicate or reassigned)')
    records = [(k, i, v) for k in ('REGION','POUR','POURED','TEARDROP') for i,v in pcb[k].items()]
    data = dict(ids=ids, pads=pads, tracks=tracks, vias=vias, ep_via_exceptions=ep)
    # U100 nominal body projection. Keep drills outside the IMU package.
    x0, y0, x1, y1 = envelopes['U100']['box']
    _check(all(math.hypot(max(x0-x, 0, x-x1), max(y0-y, 0, y-y1)) > drill/2
               for _, x, y, dia, drill, key in vias), 'Drill under U100')
    routes = routing.inspect(data)
    for check in ('off_grid', 'bends90', 'bends135', 'exposed_acute_branches', 'free_ends'):
        _check(routes[check] == 0, f'Unexpected routing {check} = {routes[check]}')
    returns = return_paths.inspect(data, records, ('SPI1_SCK', 'HSE_IN', 'HSE_OUT', 'USB_DM'))
    return_paths.check(returns)
    result = audit.audit(data, records)
    return dict(archive=path.name, sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                documents={k:len(v) for k,v in docs.items()}, components=len(ids),
                sourcing=_sourcing(), sides=dict(Counter(v['layerId'] for v in pcb['COMPONENT'].values())),
                schematic_wires=wires, matched_pins=len(pads),
                unconnected=sum(not n for n in pin_nets.values()), mounting_holes=holes,
                layers=_STACK, poured_pieces={json.loads(i)[1]:len(v['pourFill'])
                                             for i,v in pcb['POURED'].items()},
                teardrops=len(pcb['TEARDROP']), audit=result['stats'], routing=routes,
                return_paths=returns,
                first_errors=result['errors'][:8], first_warnings=result['warnings'][:8])


if __name__ == '__main__':
    try:
        report = run(sys.argv[1] if len(sys.argv) > 1 else _PATH)
    except (ValueError, KeyError, IndexError, OSError) as exc:
        print(json.dumps({'readback_error': str(exc)}, ensure_ascii=False))
        sys.exit(2)
    print(json.dumps(report, ensure_ascii=False, indent=2))
    sys.exit(int(bool(report['audit']['errors'])))
