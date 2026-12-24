# Pre-processing progress: prepare(report=True) reports 0, 10, ... 100 % once each on the console (prep_events)
# and the P3 screen (JOB_PREP); a second prepare of the same file (cached) reports nothing.
# usage: python3 tests/test_prep_progress.py
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import os, re, sys, tempfile
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'moonraker', 'components', 'p3_link'))
import core as hostcore

body = ['M109 S210', 'SPLICER_PRINT_START', 'M83', 'T0']
for k in range(30000):
    body += ['G1 X%d Y%d E0.5 F1200' % (k % 200, k % 150)]
    if k == 15000:
        body += ['T1']
body += ['SPLICER_PRINT_END']
fd, path = tempfile.mkstemp(suffix='.gcode', prefix='prep "test" ')
with os.fdopen(fd, 'w') as f:
    f.write('\n'.join(body) + '\n')
try:
    c = hostcore.Core({}, {'path': 1450., 'to_extruder': 1350., 'path_cal_id': 'p1'})
    c.on_p3_status({'state': 'idle', 'path_cal_id': 'p1', 'capabilities': {'max_rate': 2.2, 'min_segment': 80.}}, 0.)
    res = c.prepare(path, report=True)
    assert 'plan' in res, res
    pcts = [int(re.search(r'(\d+) %$', m).group(1)) for m in c.prep_events]
    assert pcts == list(range(0, 101, 10)), pcts
    preps = [l for l in c.out_p3 if l.startswith('JOB_PREP')]
    assert [int(re.search(r'PERCENT=(\d+)', l).group(1)) for l in preps] == pcts, preps
    assert all('"' not in l.split('FILE="', 1)[1][:-1] for l in preps), preps     # quotes in the name replaced
    print('  ' + c.prep_events[0]); print('  ' + c.prep_events[-1]); print('  ' + preps[5])
    c.prep_events.clear(); c.out_p3.clear()
    c.prepare(path, report=True)                                       # cached: nothing reported
    assert not c.prep_events and not c.out_p3, (c.prep_events, c.out_p3)
    c.prepare(path)                                                    # no report asked
    assert not c.prep_events
    print('test_prep_progress: ok')
finally:
    os.unlink(path)
