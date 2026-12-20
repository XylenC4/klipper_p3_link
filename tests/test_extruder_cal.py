# Extruder calibration (one filament, no splice): the real P3 job module and host core on the simulated P3 and
# printer: lengths to the gears and to the nozzle, kept only with save, scale untouched, path clear afterwards.
# usage: python3 tests/test_extruder_cal.py
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(HERE, '..', 'sim')
g = {'__name__': 'sim_e2e_lib', '__file__': os.path.join(SIM, 'sim_e2e.py')}
exec(compile(open(os.path.join(SIM, 'sim_e2e.py')).read().split('# ---- scenarios')[0], 'sim_e2e.py', 'exec'), g)
P, OUT, job, G, W, CmdErr = (g[k] for k in ('P', 'OUT', 'job', 'G', 'W', 'CmdErr'))
GEAR, NOZZLE = g['P_GEAR'], P.P_EN

def unloads(host):
    # the printer's retractions behind the extruder
    return [float(l.split()[1][1:]) for l in SENT if l.startswith('G1 E-')]
SENT = []

def run(store, save, cold=False, unclamp=True):
    drv = g['setup'](['G28'], store=store, a_true=1.01)
    core, PR = g['HOST'].core, g['PR']
    SENT.clear(); p_ = core._printer
    core._printer = lambda line: (SENT.append(line), p_(line))[1]
    PR.idx = 1
    job.cmd_JOB_REQUEST(G(ACTION='extruder_cal', A=2, LOAD_OUT=GEAR - 50., MATERIAL='PLA'))
    seen = {'stage': 'push'}
    def user(t):
        if job.step == 'unclamp':
            seen['unclamp'] = True
            assert not unloads(g['HOST']), 'retracted with the tube clamped'
            if unclamp and not job.push_ok:
                job.cmd_JOB_PUSH_OUT(G())
        if job.requests or core.state not in ('cal_wait', 'cal_confirm'):
            return
        if core.state == 'cal_confirm':
            if job.ext_cal is None or seen['stage'] == 'answered':
                return
            seen.update(stage='answered', result=dict(job.ext_cal), store=dict(store))
            if cold:
                core.pr['target'] = 0.
            job.cmd_JOB_REQUEST(G(ACTION='cal_save' if save else 'cal_discard'))
        elif seen['stage'] == 'push':
            if OUT.c_enc() >= GEAR - 0.5 or OUT.grabbed:
                job.cmd_JOB_FEED(G(GRIPPED=1)); seen['stage'] = 'feed'
            elif not job.push_extra and job.step != 'push':
                job.cmd_JOB_FEED(G(LENGTH=min(50., GEAR - OUT.c_enc() + 1.)))
        elif seen['stage'] == 'feed' and not PR.busy() and not core.cal.get('defer'):
            rest = NOZZLE - OUT.c_enc()
            if rest <= 0.5:
                seen['stage'] = 'seen'; job.cmd_JOB_REQUEST(G(ACTION='color_seen'))
            else:
                job.cmd_JOB_REQUEST(G(ACTION='extrude', LENGTH=50. if rest > 60. else 10. if rest > 12. else 2.))
    drv.user = user
    g['run_until'](lambda: core.state in ('done', 'error'), 6000)
    assert SENT[-1] == 'M104 S0' or core.state == 'error', SENT[-5:]
    return core, seen

# first time, saved
store = {}
core, seen = run(store, True)
assert core.state == 'done', (core.state, core.error, job.error)
r = seen['result']
assert r['state'] == 'wait' and r['old_path'] is None and not seen['store'], seen      # nothing stored before save
assert abs(store['to_extruder'] - GEAR) < 4. and abs(store['path'] - NOZZLE) < 4., store
assert (store['to_extruder'], store['path']) == (r['to_extruder'], r['path']) and 'scale' not in store, (store, r)
assert job.ext_cal['state'] == 'saved' and job.state == 'idle' and g['path_clear']() and not W.errors, (job.state, W.errors)
assert not W.heats and job.splices == 0, W.heats                                        # no splice, heater never on
print('  one filament, saved: encoder -> extruder %.1f (true %.1f), -> nozzle %.1f (true %.1f), no splice'
      % (store['to_extruder'], GEAR, store['path'], NOZZLE))
back = unloads(g['HOST']); k = [i for i, l in enumerate(SENT) if l.startswith('G1 E-')][0]
assert SENT[k - 1].startswith('G1 E5.00') and abs(-sum(back) - (NOZZLE - GEAR) - 20.) < 5. and max(map(abs, back)) <= 50., SENT[-9:]
print('  tube unclamped -> 5 mm out, %.0f mm back (gears -> nozzle %.0f), nozzle off' % (-sum(back), NOZZLE - GEAR))
# the tube never confirmed as unclamped: no retraction, nozzle off
core, seen = run({}, True, unclamp=False)
assert seen.get('unclamp') and core.state == 'done' and not unloads(g['HOST']), (core.state, SENT[-5:])
print('  not confirmed -> no retraction, nozzle off')
# again with other stored values: shown as before, discarded: unchanged
old = {'to_extruder': 1200., 'path': 1300., 'scale': 0.98, 'path_cal_id': 'sim'}
store = dict(old)
core, seen = run(store, False)
assert core.state == 'done' and store == old and job.ext_cal['state'] == 'discarded', (core.state, store, job.ext_cal)
assert (seen['result']['old_to_extruder'], seen['result']['old_path']) == (1200., 1300.), seen
assert job.state == 'idle' and g['path_clear']() and not W.errors
print('  discarded: the stored lengths and the scale stay')
# the nozzle switched off before saving: no cold purge, the P3 asks to unclamp the tube
store = dict(old)
core, seen = run(store, True, cold=True)
assert seen.get('unclamp') and core.state == 'done' and store['scale'] == 0.98 and abs(store['path'] - NOZZLE) < 4., (seen, store)
assert not unloads(g['HOST']), 'moved cold'
print('  nozzle off before saving: no extruder moves')
# refused: save without a result, start while something runs
core.state = 'cal_wait'; job.state = 'loading'
for act in ('cal_save', 'extruder_cal'):
    try:
        core._request(act, {'a': 1, 'load_out': 500.})
    except RuntimeError:
        pass
    else:
        raise AssertionError(act)
try:
    job.cmd_JOB_REQUEST(G(ACTION='extruder_cal', A=1, LOAD_OUT=500., MATERIAL='PLA'))
except CmdErr:
    pass
else:
    raise AssertionError('started during a job')
print('extruder calibration OK')
