# Calibration check before a print: the real PATH_CALIBRATE_APPLY of p3_inputs and the host core. A print needs a
# complete path calibration and link lengths measured with it; another path calibration resets the link's.
# usage: python3 tests/test_cal_gate.py
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(HERE, '..', 'sim')
g = {'__name__': 'sim_e2e_lib', '__file__': os.path.join(SIM, 'sim_e2e.py')}
exec(compile(open(os.path.join(SIM, 'sim_e2e.py')).read().split('# ---- scenarios')[0], 'sim_e2e.py', 'exec'), g)
P, job, G, hostcore = (g[k] for k in ('P', 'job', 'G', 'hostcore'))
inp = P.inp
inp.geometry_macro = None            # the simulator has no SET_GCODE_VARIABLE
g['setup'](['G28'], store={})
lines = ['M109 S210', 'SPLICER_PRINT_START', 'M83', 'T0', 'G1 X1020 E300 F600', 'T1', 'G1 X20 E300 F600']
LEN = {'path': 1450., 'to_extruder': 1350., 'scale': 0.98}

def core(store, state='idle', **st):
    c = hostcore.Core({}, store)
    c.on_p3_status(dict(job.get_status(0.), state=state, **st), 0.)
    return c
def refused(fn, text):
    try:
        fn()
    except RuntimeError as e:
        assert text in str(e), e
        return
    raise AssertionError('accepted, expected: ' + text)
def starts(c): return [l for l in c.out_p3 if l.startswith('JOB_START')]
def apply(state):
    inp.path_cal = {'input': 1, 'state': state, 'encoder_ok': True, 'pulses_per_mm': 51.92, 'encoder': 871.1}
    inp.cmd_PATH_CALIBRATE_APPLY(G())
    return inp.path_cal_id

# never path calibrated: no print, no link calibration
inp.path_cal_id = ''
store = dict(LEN); c = core(store)
refused(lambda: c.on_print_start(lines, 0.), 'no complete path calibration')
refused(lambda: c.cmd_calibrate(1, 2), 'no complete path calibration')
refused(lambda: c.cmd_extruder_cal(1), 'no complete path calibration')
assert not c.out_p3 and not c.calibrated()
# status not there yet: refused, the stored lengths stay
store = dict(LEN, path_cal_id='x'); c = hostcore.Core({}, store)
refused(lambda: c.on_print_start(lines, 0.), 'no calibration status')
c.on_p3_status({'state': 'idle'}, 0.)
refused(lambda: c.on_print_start(lines, 0.), 'no calibration status')
assert c.calibrated()
print('  no path calibration / no status -> refused')

# a complete one gives an id, kept by SAVE_CONFIG; applying the same result again keeps it
a = apply('done')
assert a and P.CONFIGFILE.vals[('p3_inputs', 'path_cal_id')] == a
inp.cmd_PATH_CALIBRATE_APPLY(G()); assert inp.path_cal_id == a
assert job.get_status(0.)['path_cal_id'] == a
# the link was never calibrated
c = core({}); refused(lambda: c.on_print_start(lines, 0.), 'link is not calibrated')
# calibrated with it: the print starts
store = dict(LEN, path_cal_id=a); c = core(store); c.on_print_start(lines, 0.)
assert c.state == 'prepare' and starts(c) and c.cal_missing() is None
print('  both calibrated -> the print starts')

# another path calibration: not touched while the job runs, reset after it, the scale stays
b = apply('done'); assert b != a
c.on_p3_status(dict(job.get_status(0.), state='running'), 1.); assert c.calibrated()
c.state = 'done'; c.on_p3_status(job.get_status(0.), 2.)
assert store == {'scale': 0.98, 'last_hotend': 100.} and not c.calibrated() and c.status()['calibrated'] is False, store
assert sum('is reset' in m for m in c.msgs) == 1, c.msgs
c.on_p3_status(job.get_status(0.), 3.); assert sum('is reset' in m for m in c.msgs) == 1
n = len(starts(c)); refused(lambda: c.on_print_start(lines, 4.), 'link is not calibrated'); assert len(starts(c)) == n
# lengths stored before this check existed (no id) count as old
store = dict(LEN); c = core(store); assert not c.calibrated()
# calibrating the link again stores the id of now
c.cmd_extruder_cal(1); c.cal['result'] = (1350., 1450.); c.state = 'cal_confirm'; c._cal_result(True)
assert store['path_cal_id'] == b and c.cal_missing() is None, store
print('  new path calibration -> link reset, prints refused until it is calibrated again')

# stopped half way but applied: not valid, the link is reset too
assert apply('aborted') == '' and P.CONFIGFILE.vals[('p3_inputs', 'path_cal_id')] == ''
c = core(dict(LEN, path_cal_id=b)); assert not c.calibrated()
refused(lambda: c.on_print_start(lines, 0.), 'no complete path calibration')
print('  a partly run path calibration does not count')
# files for the early check: only those that use the P3
assert c.prepare(lines)['uses_p3'] and not c.prepare(['M109 S210', 'G1 X1 E5'])['uses_p3']
print('calibration check OK')
