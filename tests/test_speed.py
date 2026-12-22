# offline test of the printer's speed while the P3 splices / calibrates: p3_job's rate_limit and the host's M220
# usage: python3 -P tests/test_speed.py
import os, sys, types
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'sim')); sys.path.insert(0, os.path.join(HERE, '..', 'moonraker', 'components', 'p3_link'))
from p3world import *
J = type(job)
def near(a, b): return a is not None and abs(a - b) < 1e-6
# P3 side: a job with given buffer level, rate, distance to the next cut
def p3(level, rate=2., cut_in=None, **kw):
    s = types.SimpleNamespace(loaded=True, state='running', ref=(0., 0.), splice_started=None, splice_cut_at=None,
        splice_head0=0., splice_marks=[(9., 26., 39.)], splice_time_default=40., slow_lead=4., buffer_threshold=5.,
        cal_rate=1.5, cal_draining=False, cal_slow=False, slow_for=None, joints_made=3, feed_run=None, end_cut=None,
        refill_margin=1., force_refill=False, sp=types.SimpleNamespace(head=0., splice_at=24.15, kerf=0.6, status={'step': ''}))
    s._level = lambda: level; s._buf_min = lambda: -1.25; s._cal_rate = lambda: rate
    s._geo = lambda k, d=None: -20.6; s._fill_target = lambda: 105.25; s._splice_push = lambda: 75.35
    s._blade_c = lambda: 0.; s._next_joint = lambda: None if cut_in is None else (cut_in, 1)
    for k, v in kw.items(): setattr(s, k, v)
    s._splice_limit = lambda *a, **k: J._splice_limit(s, *a, **k)
    return s
# between splices, plenty in the buffer: no limit
assert J._rate_limit(p3(90.), 0.) is None
# splice start, 10 mm in the buffer: at the first push (9 s) buffer_min + 5 mm is left; 30 mm: at the end (39 + 1.5 s,
# 75.35 mm pushed in by then)
assert near(J._rate_limit(p3(10., splice_started=0.), 0.), (10. - 3.75) / 9.)
assert near(J._rate_limit(p3(30., splice_started=0.), 0.), (30. + 75.35 - 3.75) / 40.5)
# the same with the buffer almost at the sensor: pause; with enough: none
assert J._rate_pause(p3(0.5, splice_started=0.), 0.) and not J._rate_pause(p3(30., splice_started=0.), 0.)
# MIN calibration: full speed until the threshold + slow_lead x rate, then calibration_rate, which stays
s = p3(60., cal_draining=True); assert J._rate_limit(s, 0.) is None
s._level = lambda: 13.; assert J._rate_limit(s, 0.) is None
s._level = lambda: 11.; assert J._rate_limit(s, 0.) == 1.5
s._level = lambda: 14.; assert J._rate_limit(s, 0.) == 1.5
print('  P3: limit in a splice, pause, MIN calibration slow only before the sensor')
# waiting for room before a cut: nothing the printer reaches until slow_lead s ahead, then the splice's rate
far = J._rate_limit(p3(80., cut_in=0.), 0.); assert far > 20., far
assert near(J._rate_limit(p3(36., cut_in=0.), 0.), (29.9 + 75.35 - 3.75) / 40.5)
print('  P3: full speed while waiting for room, slower just before the cut')
# host side: an own speed factor that shows up late is not the user's
src = open(os.path.join(HERE, 'test_core.py')).read()
ns = {'__file__': os.path.join(HERE, 'test_core.py'), '__name__': 'x'}
exec(compile(src[:src.index('# speed limit while splicing, the file')], 'test_core.py', 'exec'), ns)
c, job_ = ns['c'], ns['job']
def tick(t, lim, pf):
    c.on_p3_status(dict(job_, busy_s=10., splicing=True, rate_limit=lim, scale=1.), t)
    c.on_printer_status({'live_e': 400., 'cmd_e': 400., 'speed_factor': pf, 'busy': True})
    c.out_printer.clear(); c.tick(t)
    m = [l for l in c.out_printer if l.startswith('M220')]
    return int(m[-1].split('S')[1]) / 100. if m else None
a = tick(2., 1.5, 1.); b = tick(5., 0.9, 1.)
assert a and b and b < a < 1., (a, b)
tick(6., 0.9, a); assert c.user_factor == 1., c.user_factor          # the first one arrives now
tick(7., 0.9, b); assert c.user_factor == 1., c.user_factor
assert tick(8., None, b) == 1.                                        # no limit: full speed again
tick(9., None, 0.83); assert c.user_factor == 0.83, c.user_factor    # somebody's own value
print('  host: late M220 values of its own (%.2f, %.2f) ignored, 83 %% taken as the user\'s' % (a, b))
print('speed test OK')
