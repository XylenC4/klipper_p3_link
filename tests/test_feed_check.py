# usage: python3 -P tests/test_feed_check.py
# End-to-end (simulated printer, host core, P3 job): the P3's feed check. A whole print with encoder noise and slips
# raises no alarm (also not at the end, when the tail has passed the encoder); the printer's extruder slipping
# (filament not taken while E goes on) pauses the print with the reason, and after RESUME the print finishes.
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'sim'))
from gcodegen import generate

def world():
    src = open(os.path.join(HERE, '..', 'sim', 'sim_e2e.py')).read()
    g = {'__name__': 'sim_e2e_lib', '__file__': os.path.join(HERE, '..', 'sim', 'sim_e2e.py')}
    exec(compile(src.split('# ---- scenarios')[0], 'sim_e2e.py', 'exec'), g)
    return g

def run(stall=None):
    g = world()
    lines, truth = generate([[0], [0], [0], [0, 1], [1], [1, 0], [0]], layers=40, e_per_layer=60.)
    store = {}
    g['calibrate'](store, a_true=1.01, step=2., late=0.)
    drv = g['setup'](lines, a_true=1.01, store=store, cfg={}, scale=None)
    PR, HOST, OUT, job, clock = g['PR'], g['HOST'], g['OUT'], g['job'], g['clock']
    OUT.noise, OUT.slip_every, OUT.slip_mm = 0.05, 300., 0.5
    a0, seen = PR.a, {}
    if stall:
        ext = PR._extrude
        def extrude(de):
            e = PR.live_e
            PR.a = 0. if stall[0] <= e < stall[1] and not seen.get('resumed') else a0     # the extruder slips
            ext(de)
        PR._extrude = extrude
    g['P'].SIM_LIMIT[0] = clock.t + 40000.
    def user(t):
        # (called by the simulation's driver every 0.25 s: the P3 job's task runs nested in simulated time)
        c = HOST.core
        if stall and c.paused_by_p3 and c.paused_reason.startswith('P3 feed') and PR.paused and 'at' not in seen:
            seen['at'] = PR.live_e
            seen['resumed'] = True
            PR._exec('RESUME', False)             # the user fixed it
    drv.user = user
    g['run_until'](lambda: HOST.core.state in ('done', 'error', 'cancelled'), 40000)
    return HOST.core, job, PR, seen

c, job, PR, seen = run()
assert c.state == 'done', (c.state, c.error)
assert job.feed_stall is None, job.feed_stall
print('  whole print with encoder noise and slips: no feed alarm (%d mm)' % (PR.live_e,))
c, job, PR, seen = run(stall=(1500., 1700.))
assert 'at' in seen, ('no pause', job.feed_stall)
assert 1500. < seen['at'] < 1500. + 120., seen
assert job.feed_stall and job.feed_stall['ratio'] < 0.5, job.feed_stall
assert c.state == 'done' and not c.paused_by_p3, (c.state, c.error, c.paused_by_p3)
print('  extruder slipping from E 1500: paused at E %.0f (%s), resumed, print done' % (seen['at'], job.feed_stall))
print('feed check test OK')
