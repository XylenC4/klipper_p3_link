# Calibration: the user enters the length extruder -> nozzle, the printer heats and extrudes by itself to cal_margin
# mm before the expected colour change (one filament: the tip), then by hand. On the simulated P3 and printer.
# usage: python3 tests/test_to_color.py
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(HERE, '..', 'sim')
g = {'__name__': 'sim_e2e_lib', '__file__': os.path.join(SIM, 'sim_e2e.py')}
exec(compile(open(os.path.join(SIM, 'sim_e2e.py')).read().split('# ---- scenarios')[0], 'sim_e2e.py', 'exec'), g)
P, OUT, job, G, W, hostcore = (g[k] for k in ('P', 'OUT', 'job', 'G', 'W', 'hostcore'))
GEAR, NOZZLE = g['P_GEAR'], P.P_EN

def run(single, hotend, a_true, early=False, store=None):
    store = {} if store is None else store
    drv = g['setup'](['G28'], store=store, a_true=a_true)
    core, PR = g['HOST'].core, g['PR']
    PR.idx = 1
    if single:
        job.cmd_JOB_REQUEST(G(ACTION='extruder_cal', A=2, LOAD_OUT=GEAR - 50., MATERIAL='PLA'))
    else:
        job.cmd_JOB_REQUEST(G(ACTION='calibrate', A=1, B=2, LOAD_OUT=0., MATERIAL='PLA'))
    st = {'stage': 'push', 'by_hand': 0}
    def rest(target):
        return target - (OUT.c_enc() - (0. if single else job.joint_c[0]))
    def user(t):
        if job.requests or core.state not in ('cal_wait', 'cal_confirm'):
            return
        if core.state == 'cal_confirm':
            if job.ext_cal and st['stage'] == 'seen':
                st['stage'] = 'saved'; job.cmd_JOB_REQUEST(G(ACTION='cal_save'))
        elif st['stage'] == 'push':
            st.setdefault('out', OUT.c_enc())
            if OUT.c_enc() >= GEAR - 0.5 or OUT.grabbed:
                job.cmd_JOB_FEED(G(GRIPPED=1)); st['stage'] = 'length'
            elif not job.push_extra and job.step != 'push':
                job.cmd_JOB_FEED(G(LENGTH=min(200., GEAR - OUT.c_enc() + 1.)))
        elif st['stage'] == 'length':
            st['stage'] = 'auto'; job.cmd_JOB_REQUEST(G(ACTION='to_color', HOTEND=hotend, TEMP=210))
        elif st['stage'] == 'auto' and job.cal_expect:
            if early and rest(NOZZLE) < 60.:
                st['stage'] = 'seen'; job.cmd_JOB_REQUEST(G(ACTION='color_seen'))
            elif not job.cal_expect['auto'] and not PR.busy():
                st['stop'] = rest(job.cal_expect['path']); st['stage'] = 'hand'
        elif st['stage'] == 'hand' and not PR.busy() and not core.cal.get('defer'):
            if rest(NOZZLE) <= 0.5:
                st['stage'] = 'seen'; job.cmd_JOB_REQUEST(G(ACTION='color_seen'))
            else:
                st['by_hand'] += 1; job.cmd_JOB_REQUEST(G(ACTION='extrude', LENGTH=2.))
    g['HOST'].core.cfg['cal_scale_max'] = 20.
    return core, st, store, drv, user

def go(*a, **k):
    core, st, store, drv, user = run(*a, **k)
    drv.user = user
    return core, st, store
H = NOZZLE - GEAR
for single in (False, True):
    for a_true in (1.01, 0.91, 1.08):            # what the extruder really pulls per mm of E
        core, st, store = go(single, H, a_true)
        g['run_until'](lambda: core.state in ('done', 'error') or st['stage'] == 'seen' and 'path' in store, 3000)
        assert core.state != 'error' and 'stop' in st, (core.state, core.error, st)
        assert 7. <= st['stop'] <= 11., st        # 10 mm before, never past it
        assert abs(store['path'] - NOZZLE) < 5. and abs(store['to_extruder'] - GEAR) < 5., store
        print('  %s, E scale %.2f: stopped %.1f mm before the expected point, then %d x 2 mm by hand'
              % ('one filament' if single else 'two filaments', a_true, st['stop'], st['by_hand']))
# the first piece: the shortest possible + 5 mm, also with a stored scale; the tip just out of the P3
for scale in (None, 0.91072):
    core, st, store = go(False, H, 1.01, store={} if scale is None else {'scale': scale})
    g['run_until'](lambda: core.state == 'error' or 'path' in store, 3000)
    first = job.capabilities()['first_min']
    assert core.state != 'error' and not W.errors and job.splices == 1, (core.error, W.errors, job.splices)
    assert abs(job.joint_c[0] - first - 5.) < 1.5 and abs(st['out'] - 100.) < 3. and abs(store['path'] - NOZZLE) < 5., \
        (job.joint_c, first, st, store)
    run_ = job.cal_run
    assert run_ and run_['scale_max'] == core.cfg['cal_scale_max'] and abs(run_['tube'] + run_['hotend'] - store['path']) < 0.2, run_
    print('  first piece %.1f mm (shortest %.1f), tip %.0f mm past the encoder, scale %s' % (job.joint_c[0], first, st['out'], scale))
# length 40 mm too long: the colour shows while it still extrudes by itself -> stops there
core, st, store = go(False, H + 100., 1.01, early=True)
g['run_until'](lambda: 'path' in store or core.state == 'error', 3000)
assert 'path' in store and not core.cal.get('auto') and job.cal_expect['auto'] is False, (core.state, store)
print('  colour seen while extruding by itself -> stops and takes it')

# link only: heating is waited for, buttons refused meanwhile, a slipping extruder stops it
c = hostcore.Core({}, {})
p3 = {'state': 'loading', 'step': 'loading', 'encoder': 630., 'joint_c': [200.], 'path_cal_id': 'p', 'gripped': True}
def tick(t, **kw):
    p3.update(kw); c.now = t; c.idle_since = t - 5.; c.on_p3_status(dict(p3), t); c._tick_cal_wait(t)
c.state = 'cal_wait'; c.cal = {'a': 1, 'b': 2, 'fed': 0., 'path_cal_id': 'p'}
c.pr.update({'target': 0., 'temp': 25., 'min_extrude': 170.})
for bad in (5., 4000.):
    try: c._request('to_color', {'hotend': bad, 'temp': 210.}); raise AssertionError(bad)
    except RuntimeError: pass
tick(10.); c._request('to_color', {'hotend': 143., 'temp': 210.}); tick(20.); tick(21.)
assert 'M104 S210' in c.out_printer and 'JOB_CAL EXPECT=773.0 MARGIN=10.0 AUTO=1' in c.out_p3, (c.out_printer, c.out_p3)
assert not any(x.startswith('G1') for x in c.out_printer)
for act in ('extrude', 'to_color'):
    try: c._request(act, {'length': 10., 'hotend': 143., 'temp': 210.}); raise AssertionError(act)
    except RuntimeError as e: assert 'by itself' in str(e), e
c.pr.update({'target': 210., 'temp': 150.}); tick(30.); assert not any(x.startswith('G1') for x in c.out_printer)
c.pr['temp'] = 209.; tick(40.); assert 'G1 E25.00 F300' in c.out_printer, c.out_printer
tick(50., encoder=631.)                         # 25 mm extruded, 1 mm moved
assert not c.cal.get('auto') and any('does not pull' in m for m in c.msgs) and c.out_p3[-1].endswith('AUTO=0')
n = len(c.out_printer); tick(60.); assert len(c.out_printer) == n
c._request('extrude', {'length': 2.}); tick(70.); assert any('E2.00' in x for x in c.out_printer)
print('  waits for the nozzle, refuses the buttons meanwhile, slipping extruder -> stops')
print('automatic feed to the colour change OK')
