# The slicer's wipe tower in a print file, for the Klipper module p3_tower: which bytes of the file are tower
# (constant speed), and from where to where the nozzle is hotter for a colour change's purge.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import math, re

_WORD = re.compile(r'([XYZEF])\s*([-+]?(?:\d+\.?\d*|\.\d+))')
ACC = 1250.                         # mm/s^2, time estimate only
TYPES = ('wipe tower', 'prime tower')

def is_tower(raw):
    # ';TYPE:...' comment -> True / False, anything else -> None
    if raw[:6].upper() != ';TYPE:':
        return None
    return raw[6:].strip().lower() in TYPES

def settings(cfg):
    """[p3_tower] as Klipper reports it -> dict, None when missing or off"""
    if not cfg or not cfg.get('enabled', True):
        return None
    return {k: float(cfg.get(k, d)) for k, d in (('speed', 0.), ('temperature', 0.), ('first_layer_speed', 0.),
                                                 ('heat_lead', 17.), ('cool_lead', 10.))}

def _time(d, v):
    # a move from and to standstill: short moves a little too long, so the heating starts early rather than late
    if d <= 0. or v <= 0.:
        return 0.
    return d / v + v / ACC if d >= v * v / ACC else 2. * math.sqrt(d / ACC)

def scan(data, cfg, start_marker='SPLICER_PRINT_START'):
    """data: the print file's bytes. -> {'size', 'tower', 'first', 'heat': [[first byte, byte behind the last]],
    'flow': mm2 of the thickest long tower line}"""
    t = 0.
    offs, times = [], []
    pos, feed, abs_xyz, abs_e, e_last = [0., 0., 0.], 1500., True, True, 0.
    tower, layers, z, start, off = None, 0, None, 0, 0
    visits = []                     # [first line, line behind the last, first layer, colour change]
    area = math.pi * 1.75 ** 2 / 4.
    flow = 0.
    raws = data.split(b'\n')
    for k, rb in enumerate(raws):
        offs.append(off)
        times.append(t)
        off += len(rb) + 1
        raw = rb.decode('utf-8', 'replace').strip()
        if not start and raw.upper().startswith(start_marker):
            start = k + 1
        if raw.startswith(';LAYER_CHANGE'):
            layers += 1
        it = is_tower(raw)
        if it is not None:
            if it and tower is None:
                tower = [k, None, layers <= 1, False]
            elif not it and tower is not None:
                tower[1] = k
                visits.append(tower)
                tower = None
        line = raw.split(';', 1)[0].strip().upper()
        if not line:
            continue
        cmd = line.split()[0]
        if tower is not None and re.match(r'^T\d+$', cmd):
            tower[3] = True
        if cmd == 'M82': abs_e = True
        elif cmd == 'M83': abs_e = False
        elif cmd == 'G90': abs_xyz = abs_e = True
        elif cmd == 'G91': abs_xyz = abs_e = False
        elif cmd in ('G92', 'G0', 'G1', 'G2', 'G3'):
            w = dict((a, float(v)) for a, v in _WORD.findall(line[len(cmd):]))
            if cmd == 'G92':
                e_last = w.get('E', e_last)
                pos = [w.get(a, p) for a, p in zip('XYZ', pos)]
                continue
            feed = w.get('F', feed)
            new = [(w[a] if abs_xyz else p + w[a]) if a in w else p for a, p in zip('XYZ', pos)]
            d = math.sqrt(sum((a - b) ** 2 for a, b in zip(new, pos)))
            de = ((w['E'] - e_last) if abs_e else w['E']) if 'E' in w else 0.
            if 'E' in w and abs_e:
                e_last = w['E']
            v = feed / 60.
            if tower is not None and de > 0. and new[:2] != pos[:2]:
                v = (cfg['first_layer_speed'] if tower[2] else cfg['speed']) or v
                if d > 5. and not tower[2]:
                    flow = max(flow, de * area / d)
            t += _time(d if d > 0. else abs(de), v)
            pos = new
    if tower is not None:
        tower[1] = len(raws) - 1
        visits.append(tower)
    offs.append(off)
    times.append(t)
    visits = [v for v in visits if v[0] >= start]
    def span(a, b):
        return [offs[a], offs[b]]
    heat, behind = [], start
    for a, b, first, change in visits:
        if change and cfg['temperature']:
            i = a
            while i > behind and times[a] - times[i] < cfg['heat_lead']:
                i -= 1
            j = b
            while j > a + 1 and times[b] - times[j] < cfg['cool_lead']:
                j -= 1
            heat.append(span(i, j))
        behind = b
    return {'size': len(data), 'tower': [span(a, b) for a, b, first, c in visits if not first],
            'first': [span(a, b) for a, b, first, c in visits if first], 'heat': heat, 'flow': flow}

def commands(plan):
    """the plan as G-code for Klipper (None: only forget the old one)"""
    out = ['_SPLICER_TOWER_PLAN CLEAR=1 SIZE=%d' % (plan['size'] if plan else 0,)]
    for key in ('tower', 'first', 'heat') if plan else ():
        r = plan[key]
        for k in range(0, len(r), 25):
            out.append('_SPLICER_TOWER_PLAN %s=%s' % (key.upper(), ','.join('%d:%d' % tuple(x) for x in r[k:k + 25])))
    return out
