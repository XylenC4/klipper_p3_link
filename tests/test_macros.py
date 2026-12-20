# Renders the macros of config/p3_host.cfg with jinja2 like Klipper (expressions in { }) and checks the
# G-code and remote method calls they produce.  usage: python3 tests/test_macros.py
import os, re, jinja2
HERE = os.path.dirname(os.path.abspath(__file__))
text = open(os.path.join(HERE, '..', 'config', 'p3_host.cfg')).read()
macros, cur, key = {}, None, None
for line in text.splitlines():
    if line.startswith('#') or not line.strip():
        continue
    m = re.match(r'^\[gcode_macro (\w+)\]', line)
    if m:
        cur = macros[m.group(1)] = {'gcode': [], 'vars': {}}; key = None; continue
    m = re.match(r'^(\w+):\s*(.*)$', line)
    if m:
        key = m.group(1)
        if key == 'gcode' and m.group(2):
            cur['gcode'].append(m.group(2))
        elif key.startswith('variable_'):
            cur['vars'][key[9:]] = eval(m.group(2))
        continue
    if key == 'gcode':
        cur['gcode'].append(line.strip())
env = jinja2.Environment('{%', '%}', '{', '}')
def render(name, params=None, can_extrude=True, e=12.5, target=210.):
    calls = []
    def remote(method, **kw):
        calls.append((method, kw)); return ''
    def raise_error(msg):
        raise RuntimeError(msg)
    printer = {'gcode_macro ' + n: m['vars'] for n, m in macros.items()}
    printer['extruder'] = {'can_extrude': can_extrude, 'target': target}
    printer['configfile'] = {'settings': {'extruder': {'min_extrude_temp': 180.}}}
    printer['toolhead'] = {'position': {'e': e}}
    class Obj(dict):
        def __getattr__(s, k):
            v = s[k]; return Obj(v) if isinstance(v, dict) else v
    out = env.from_string('\n'.join(macros[name]['gcode'])).render(
        printer=Obj(printer), params=params or {}, action_call_remote_method=remote, action_raise_error=raise_error)
    return [l.strip() for l in out.splitlines() if l.strip()], calls
g, c = render('SPLICER_PRINT_START')
assert g == ['PAUSE'] and c == [('p3_print_start', {})], (g, c)
g, c = render('SPLICER_PRINT_END')
assert g == [], g                                   # no retraction: the P3 cuts off
assert c == [('p3_print_end', {})]
for t in range(8):
    g, c = render('T%d' % t)
    assert g == ['SPLICER_TOOL T=%d' % t], g
g, c = render('SPLICER_TOOL', {'T': '3'}, e=1234.5)
assert c == [('p3_tool', {'tool': 3, 'e': 1234.5})], c
g, c = render('SPLICER_CALIBRATE', {'A': '2', 'B': '4'})
assert c == [('p3_calibrate', {'a': 2, 'b': 4})], c
# cold nozzle: a Mainsail prompt with the temperatures (each button reruns it with TEMP=), the P3 is not started
g, c = render('SPLICER_CALIBRATE', {'A': '1', 'B': '2'}, can_extrude=False, target=0.)
assert not c and any('prompt_show' in l for l in g), (g, c)
assert 'RESPOND TYPE=command MSG="action:prompt_button PETG 240 C|SPLICER_CALIBRATE A=1 B=2 TEMP=240|primary"' in g, g
# TEMP=: heats (no waiting: the P3 prepares meanwhile) and starts
g, c = render('SPLICER_CALIBRATE', {'A': '1', 'B': '2', 'TEMP': '240'}, can_extrude=False, target=0.)
assert 'M104 S240.0' in g and c == [('p3_calibrate', {'a': 1, 'b': 2})], (g, c)
for kw in ({'params': {'TEMP': '150'}, 'target': 0.}, ):
    try:
        render('SPLICER_CALIBRATE', **kw); assert False
    except RuntimeError as e:
        print('  refused:', e)
# print start with a cold nozzle: fine (anywhere in the start G-code; the host asks to heat before loading)
g, c = render('SPLICER_PRINT_START', target=0.)
assert g == ['PAUSE'] and c == [('p3_print_start', {})], (g, c)
g, c = render('SPLICER_PRINT_START', target=200.)          # heating, not there yet: the host waits before loading
assert c == [('p3_print_start', {})], c
assert render('SPLICER_PUSH')[1] == [('p3_push', {'length': 50.0})]
assert render('SPLICER_FEED', {'LENGTH': '5'})[1] == [('p3_feed', {'length': 5.0})]
for n, m in (('SPLICER_COLOR_SEEN', 'p3_color_seen'), ('SPLICER_LOAD_RETRY', 'p3_load_retry'), ('SPLICER_UNLOAD', 'p3_unload'),
             ('SPLICER_STATUS', 'p3_status')):
    assert render(n)[1] == [(m, {})], n
print('  %d macros rendered' % (len(macros),))
# Klipper's rule for command names (gcode.py register_command): upper case, letters / digits / '_', no digit
# as the first or second character unless it is a traditional G-code (T0 ... T7)
import re
for name in re.findall(r'^\[gcode_macro (\S+)\]', text, re.M):
    trad = re.match(r'^[A-Z][0-9]+$', name)
    assert trad or (name.upper() == name and name.replace('_', 'A').isalnum() and not name[0].isdigit()
                    and not name[1:2].isdigit()), 'Klipper refuses the macro name ' + name
print('macro test OK')
