# Purge tower: the link's file scan (tower.py), its commands, and the Klipper module p3_tower with a fake Klipper that
# works through the file like virtual_sdcard.  usage: python3 tests/test_tower.py
import os, re, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'moonraker', 'components', 'p3_link'))
sys.path.insert(0, os.path.join(HERE, '..', 'klippy', 'extras'))
import core, planner, tower, p3_tower

def make(layers=4, eol='\n'):
    L = ['; géneré', 'M104 S210', 'SPLICER_PRINT_START', 'M109 S210', 'M83', 'T0']
    tool = 0
    for k in range(1, layers + 1):
        L += [';LAYER_CHANGE', ';Z:%.1f' % (0.2 * k), 'G1 Z%.1f F600' % (0.2 * k), ';TYPE:Perimeter', 'G1 F3000']
        for n in range(60):
            L.append('G1 X%d Y10 E2' % (90 if n % 2 else 10))
        L += ['G1 X100 Y100 F12000', ';TYPE:Wipe tower']
        if k != 3:                              # layer 3: the tower without a colour change
            tool = 1 - tool
            L += ['; CP TOOLCHANGE START', 'M104 S210', 'G1 E-2 F2100', 'T%d' % tool, 'G1 E2 F2100', '; CP TOOLCHANGE WIPE']
        for n in range(45):
            L.append('G1 X%d Y%d E1.5 F%d' % (100 if n % 2 else 140, 100 + n, 2000 + 100 * n))
        L.append('G1 X150 F7200')               # a travel: keeps its speed
    L += [';TYPE:Custom', 'SPLICER_PRINT_END', 'M104 S0', 'G1 X0 Y0 E1 F1200']
    L += ['; filament_diameter = 1.75,1.75', '']
    return eol.join(L).encode()

class Heater:
    target_temp = 0.
    log = []
    def set_temp(s, t): s.target_temp = t; s.log.append(t)
class Next:
    def __init__(s): s.moves = []; s.pos = [0.] * 4
    def get_position(s): return list(s.pos)
    def move(s, p, v): s.moves.append((list(p), v)); s.pos = list(p)
class GMove:
    factor = 1.
    def set_move_transform(s, t, force=False): assert force; s.t = t; return s.next
    def get_status(s, e=None): return {'speed_factor': s.factor}
class SD: file_position = file_size = 0; cmd_from_sd = False
class Gcmd:
    error = RuntimeError
    def __init__(s, line): s.p = dict(x.split('=') for x in line.split()[1:])
    def get(s, k, d=None): return s.p.get(k, d)
    def get_int(s, k, d=None): return int(s.p.get(k, d))
class Printer:
    def __init__(s):
        s.ev = {}; s.cmds = {}; s.heater = Heater(); s.heater.log = []; s.gm = GMove(); s.gm.next = Next(); s.sd = SD()
        ext = type('E', (), {'get_heater': lambda _: s.heater})()
        gc = type('G', (), {'register_command': lambda _, n, f, desc=None: s.cmds.__setitem__(n, f)})()
        s.o = {'gcode': gc, 'gcode_move': s.gm, 'virtual_sdcard': s.sd, 'extruder': ext}
    def lookup_object(s, n, d=None): return s.o.get(n, d)
    def register_event_handler(s, n, f): s.ev[n] = f
class Config:
    def __init__(s, p, v): s.p = p; s.v = v
    def get_printer(s): return s.p
    def getboolean(s, k, d): return s.v.get(k, d)
    def getfloat(s, k, d, minval=None): return float(s.v.get(k, d))

def run(data, cfg, factor=1., plan=True, m104=None):
    """-> per extruding / travel move: (line number, type, speed, heater target)"""
    p = Printer(); mod = p3_tower.P3Tower(Config(p, cfg)); p.ev['klippy:ready'](); p.gm.factor = factor
    nx, sd, t = p.gm.next, p.sd, p.gm.next
    st = tower.settings(cfg)
    cmds = tower.commands(tower.scan(data, st) if st and plan else None)
    sd.file_size = len(data); out = []; pos = [0.] * 4; f = 25.; typ = ''
    move = p.gm.t.move if hasattr(p.gm, 't') else nx.move
    for n, rb in enumerate(data.split(b'\n')):
        l = rb.decode().strip(); sd.cmd_from_sd = True
        if l.startswith(';TYPE:'): typ = l[6:]
        c = l.split(';')[0].split()
        if c and c[0] == 'SPLICER_PRINT_START':
            for x in cmds: p.cmds['_SPLICER_TOWER_PLAN'](Gcmd(x))
        elif c and c[0] in ('M104', 'M109'): p.heater.set_temp(float(c[1][1:]))
        elif c and c[0] == 'G1':
            e = 0.
            for w in c[1:]:
                a, v = w[0], float(w[1:])
                if a == 'F': f = v / 60.
                elif a == 'E': pos[3] += v; e = v
                else: pos['XYZ'.index(a)] = v
            flat = any(w[0] in 'XY' for w in c[1:])
            move(list(pos), f * factor)
            out.append((n, typ, 'ext' if e > 0 and flat else 'other', round(nx.moves[-1][1], 3), f * factor, p.heater.target_temp))
        sd.cmd_from_sd = False
        sd.file_position += len(rb) + 1
    return out, p, mod

CFG = {'enabled': True, 'speed': 140., 'temperature': 220.}
for eol in ('\n', '\r\n'):
    data = make(eol=eol)
    for factor in (1., 0.6):
        out, p, mod = run(data, CFG, factor)
        first_end = next(i for i, l in enumerate(data.split(b'\n')) if b';Z:0.4' in l)
        for n, typ, kind, v, want, temp in out:
            if typ == 'Wipe tower' and kind == 'ext' and n > first_end: want = 140. * factor
            assert abs(v - want) < 0.001, (n, typ, kind, v, want)
tw = [o for o in out if o[1] == 'Wipe tower' and o[2] == 'ext']
print('  constant 140 mm/s on the tower, not on its travels, the first layer or the part; M220 60 %% -> %.0f mm/s' % tw[-1][3])
out, p, mod = run(data, CFG)
assert p.heater.log == [210., 210., 220., 210., 220., 210.] + [220., 210., 220., 210.] * 2 + [0.], p.heater.log
hot = [n for n, typ, k, v, w, t in out if t == 220.]
L = data.split(b'\n')
changes = [i for i, l in enumerate(L) if re.match(rb'T\d', l)][1:]
assert len(changes) == 3 and all(any(abs(n - c) <= 3 for n in hot) for c in changes)
assert not [n for n in hot if b';Z:0.6' in b''.join(L[max(0, n - 30):n]) and n < changes[2] - 60]
assert out[-1][5] == 0. and mod.base is None
print('  220 C at the %d colour changes (the M104 in the tool change does not end it), 210 C after them, 0 at the end' % len(changes))
# switched off, no plan, another file, only one of the two
for cfg, kw in ((dict(CFG, enabled=False), {}), (CFG, {'plan': False}), ({}, {})):
    out, p, mod = run(data, cfg, **kw)
    assert all(abs(o[3] - o[4]) < 1e-3 for o in out) and 220. not in p.heater.log
out, p, mod = run(data, {'temperature': 220.})
assert all(abs(o[3] - o[4]) < 1e-3 for o in out) and 220. in p.heater.log
out, p, mod = run(data, {'speed': 140.})
assert any(abs(o[3] - 140.) < 1e-3 for o in out) and 220. not in p.heater.log
out, p, mod = run(data, dict(CFG, first_layer_speed=60.))
assert {o[3] for o in out if o[1] == 'Wipe tower' and o[2] == 'ext'} == {60., 140.}
mod.sdcard.file_position = mod.ranges['TOWER'][0][0]; mod.sdcard.cmd_from_sd = True
def v_of():
    q = list(mod.last); q[0] += 1.; q[3] += 1.; mod.move(q, 10.); return p.gm.next.moves[-1][1]
assert v_of() == 140.
mod.sdcard.cmd_from_sd = False; assert v_of() == 10.            # a manual move while the print is paused there
mod.sdcard.cmd_from_sd = True; mod.sdcard.file_size += 1; assert v_of() == 10.          # another file
mod.sdcard.file_size -= 1
p.heater.target_temp = 0.; mod.sdcard.file_position = mod.ranges['HEAT'][0][0]; v_of()
assert p.heater.target_temp == 0.                               # heater switched off: stays off
p.ev['virtual_sdcard:reset_file'](); assert mod.size == 0 and not mod.ranges['TOWER']
print('  off without a plan / section, for another file, for moves not from the file; a heater at 0 stays off')
# the link: sends it at the print start, the amounts of the plan do not change, the rates do
import tempfile
fn = os.path.join(tempfile.mkdtemp(), 'a.gcode'); open(fn, 'wb').write(data)
def link(cfg):
    c = core.Core({}, {'path': 772.9, 'to_extruder': 629.5, 'path_cal_id': 'p1'})
    c.on_p3_status({'state': 'idle', 'path_cal_id': 'p1', 'capabilities': {'max_rate': 2.2, 'min_segment': 60.}}, 0.)
    c.on_printer_status({'min_extrude': 180., 'tower': cfg}); c.on_print_start(fn, 0.)
    return c
a, b = link(None), link(dict(CFG))
sent = [l for l in b.out_printer if l.startswith('_SPLICER_TOWER_PLAN')]
assert not [l for l in a.out_printer if 'TOWER' in l] and sent[0] == '_SPLICER_TOWER_PLAN CLEAR=1 SIZE=%d' % len(data) and len(sent) == 4, sent
assert a.plan['segments'] == b.plan['segments'] and a.plan['changes'] == b.plan['changes'] and a.plan['rates'] != b.plan['rates']
print('  ' + [m for m in b.msgs if 'purge tower' in m][0])
off = link(dict(CFG, enabled=False))
assert [l for l in off.out_printer if 'TOWER' in l] == ['_SPLICER_TOWER_PLAN CLEAR=1 SIZE=0'] and off.plan['rates'] == a.plan['rates']
print('tower test OK')
