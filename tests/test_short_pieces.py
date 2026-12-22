# usage: python3 tests/test_short_pieces.py [file.gcode]
# Colour pieces shorter than the P3 makes (capabilities min_segment, in string mm = scale * E) fail the file check
# with the pieces and the purge volume that fixes them; the first and the last piece are not checked here.
import os, sys, tempfile
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'moonraker', 'components', 'p3_link'))
sys.path.insert(0, os.path.join(HERE, '..', 'sim'))
from core import Core
from gcodegen import generate
c = Core(cfg={'splice_offset': 0.})
c.store['scale'] = 0.9
plan = {'segments': [[1, 50.], [2, 100.], [3, 70.], [1, 60.], [2, 30.]], 'diameters': {0: 1.75}}
c.p3 = {'capabilities': {'min_segment': 60.}}
m = c.short_pieces(plan)
assert m and '1 colour piece is shorter' in m and '30 mm3' in m, m
assert 'piece 3 (input 3) 63' not in m and 'piece 4 (input 1) 54 mm' in m, m
assert c.short_pieces(plan, need=50.) is None                   # last (30) and first (50) not checked
c.p3 = {}
assert c.short_pieces(plan) is None                              # P3 limits not known: no check here
# a generated file: its pieces are long enough
lines, truth = generate([[0], [0, 1], [1, 2], [2]], layers=8)
path = os.path.join(tempfile.mkdtemp(), 'f.gcode')
open(path, 'w').write('\n'.join(['SPLICER_PRINT_START'] + lines + ['SPLICER_PRINT_END']) + '\n')
c.p3 = {'capabilities': {'min_segment': 60., 'first_min': 10.}}
assert 'plan' in c.prepare(path), c.prepare(path)
c.p3 = {'capabilities': {'min_segment': 5000., 'first_min': 10.}}  # (another limit: not the cached result)
assert 'colour piece' in c.prepare(path).get('error', ''), c.prepare(path)
if len(sys.argv) > 1:
    for need in (60., 80.):
        c.p3 = {'capabilities': {'min_segment': need, 'first_min': 142.2}}; c.store['scale'] = 0.9111
        print(need, c.prepare(sys.argv[1]).get('error') or 'ok')
print("short pieces test OK")
