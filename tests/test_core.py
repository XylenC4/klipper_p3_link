# Host core details found with real slicer files: the start tool selected again after the start code is no
# tool change, M220 S100 from the file (wipe tower) does not override the P3's speed limit, the margin counts
# only while the P3 splices, JOB_REF answers from the position history with the clock offset.
# usage: python3 tests/test_core.py
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'moonraker', 'components', 'p3_link'))
import core as hostcore

lines = ['M109 S210', 'SPLICER_PRINT_START', 'M82', 'G92 E0', 'G1 X10 E20 F500', 'G92 E0', 'M83', 'T0',
         'G1 X1020 E300 F600', 'T1', 'G1 X20 E300 F600', 'T0', 'G1 X1020 E300 F600']
c = hostcore.Core({}, {'path': 1450., 'to_extruder': 1350., 'path_cal_id': 'p1'})
c.on_p3_status({'state': 'idle', 'path_cal_id': 'p1', 'capabilities': {'max_rate': 2.2, 'min_segment': 80., 'feed_speed': 15.,
                                                  'splice_time': 40., 'buffer_usable': 94.}}, 0.)
c.on_print_start(lines, 0.)
assert c.plan['first_tool'] == 0 and len(c.plan['changes']) == 2, c.plan
c.state = 'printing'; c.e0 = 0.
# the slicer's T0 after the start code: no tool change, no JOB_SHIFT
c.out_p3.clear(); c.on_tool(0, 20.)
assert c.tool_changes == 0 and not c.out_p3, (c.tool_changes, c.out_p3)
c.on_tool(1, 320.); c.on_tool(1, 320.)                 # T1 twice: one change
assert c.tool_changes == 1 and not [l for l in c.out_p3 if 'JOB_SHIFT' in l], c.out_p3
print('  start tool again after the start code: no tool change')
# margin: no splice -> no limit while the printer pulls slower than the P3 feeds; splicing -> buffer / rate - busy
job = {'state': 'running', 'usable_level': 60., 'busy_s': 0., 'splicing': False, 'segment': 1,
       'capabilities': {'max_rate': 2.2, 'feed_speed': 15., 'buffer_usable': 94., 'splice_time': 40.}}
c.on_p3_status(dict(job), 1.)
assert c._margin(4.) > 1e8 and abs(c._margin(20.) - 60. / (20. - 13.5)) < 1e-6
c.on_p3_status(dict(job, busy_s=10., splicing=True), 1.)
assert abs(c._margin(4.) - (60. / 4. - 10.)) < 1e-6
print('  margin: unlimited between splices, buffer / rate - busy while splicing')
c.on_p3_status(dict(job, busy_s=10., splicing=True, rate_limit=1.5, scale=1.), 1.)
# speed limit while splicing, the file resets it with M220 S100: the host sends its own again
c.on_printer_status({'live_e': 400., 'cmd_e': 400., 'speed_factor': 1., 'busy': True})
c.out_printer.clear(); c.tick(2.)
lim = [l for l in c.out_printer if l.startswith('M220')]
assert lim and int(lim[-1].split('S')[1]) < 100, c.out_printer
f = int(lim[-1].split('S')[1]) / 100.
c.on_printer_status({'speed_factor': f}); c.out_printer.clear(); c.tick(2.5)
assert not [l for l in c.out_printer if l.startswith('M220')], c.out_printer
c.on_printer_status({'speed_factor': 1.}); c.out_printer.clear(); c.tick(3.)
again = [l for l in c.out_printer if l.startswith('M220')]
assert again and int(again[-1].split('S')[1]) == round(100 * f), (again, f)
assert c.user_factor == 1.
c.on_printer_status({'speed_factor': 0.8}); c.out_printer.clear(); c.tick(3.5)
assert c.user_factor == 0.8, c.user_factor
print('  M220 S100 from the file while splicing: the host limit again (%s); other values: the user\'s' % again[-1])
# JOB_REF: P3 clock 500 s ahead, printer positions every 0.25 s, reference at P3 time 510.6 -> host 10.6
c2 = hostcore.Core({}, {})
c2.clock_sample(1.00, 1.10, 501.06)                  # round trip 0.1: offset 501.06 - 1.05 = 500.01
c2.clock_sample(2.00, 2.02, 502.01)                  # round trip 0.02: offset 500.00 (used)
assert abs(c2.clock_offset()[0] - 500.) < 1e-6
for k in range(80):
    c2.on_live_e(k * 0.25, 3. * k * 0.25)           # 3 mm/s
c2.sync_base = 0.; c2.p3 = {'ref_pending': [[7, 510.6]]}
c2._answer_refs(20.)
assert c2.out_p3 == ['JOB_REF ID=7 E=31.800'], c2.out_p3
c2._answer_refs(20.5)
assert c2.out_p3 == ['JOB_REF ID=7 E=31.800'], c2.out_p3   # answered once
c2.p3 = {'ref_pending': [[8, 525.]]}; c2._answer_refs(21.)   # not reported yet by the printer: wait
assert len(c2.out_p3) == 1
print('  JOB_REF from the position history: %s' % c2.out_p3[0])
# nozzle temperature: cold target refused, heating waits before extruding, unknown (simulation) unchecked
c = hostcore.Core({}, {})
c.pr.update({'target': 0., 'temp': 25., 'min_extrude': 170.})
try:
    c._hot('SPLICER_FEED'); raise AssertionError('cold nozzle accepted')
except RuntimeError as e:
    assert 'not heated' in str(e)
c.pr.update({'target': 210., 'temp': 150.})
c._hot('SPLICER_FEED')
c._printer('M83'); c._printer('G1 E5.00 F300')
assert c.out_printer == ['M83', 'TEMPERATURE_WAIT SENSOR=extruder MINIMUM=205', 'G1 E5.00 F300'], c.out_printer
c.out_printer = []; c.pr['temp'] = 208.
c._printer('G1 E5.00 F300')
assert c.out_printer == ['G1 E5.00 F300'], c.out_printer
c2 = hostcore.Core({}, {}); c2._hot('x'); assert c2._hot_wait() is None
caps = {'state': 'idle', 'path_cal_id': 'p1', 'capabilities': {'max_rate': 2.2, 'min_segment': 80., 'feed_speed': 15., 'splice_time': 40.,
                                          'buffer_usable': 94.}}
# LOAD_OUT from the stored calibration: 10 mm before the gears; the
# stored values go along for the loading screen
for store, cfg, load_out in (({'path': 1450., 'to_extruder': 1350., 'path_cal_id': 'p1'}, {}, 'LOAD_OUT=1340.0'),):
    c3 = hostcore.Core(cfg, store); c3.on_p3_status(caps, 0.); c3.on_print_start(lines, 0.)
    js = [l for l in c3.out_p3 if l.startswith('JOB_START')][0]
    assert (load_out in js) if load_out else 'LOAD_OUT' not in js, js
    assert ('TO_EXTRUDER=1350.0 PATH=1450.0' in js) == bool(store), js
print('  nozzle checks and load position OK')
# P3 job stopped (STOP on the P3), failed before the print ran or a P3 error while printing: cancel (red message);
# on_p3_error: pause keeps a print with a P3 error paused
for jst, printing, cmd, mode in (('aborted', False, 'CANCEL_PRINT', 'cancel'), ('aborted', True, 'CANCEL_PRINT', 'cancel'),
                                 ('error', False, 'CANCEL_PRINT', 'cancel'), ('error', True, 'CANCEL_PRINT', 'cancel'),
                                 ('error', True, 'PAUSE', 'pause'), ('aborted', True, 'CANCEL_PRINT', 'pause')):
    c4 = hostcore.Core({'on_p3_error': mode}, {'path': 1450., 'to_extruder': 1350., 'path_cal_id': 'p1'}); c4.on_p3_status(caps, 0.); c4.on_print_start(lines, 0.)
    if printing:
        c4._start_printing()
    c4.out_printer.clear()
    c4.on_p3_status({'state': jst, 'error': 'stopped at home'}, 1.); c4.tick(1.)
    assert c4.state == 'error' and cmd in c4.out_printer, (jst, printing, c4.out_printer)
    assert ('CANCEL_PRINT' in c4.out_printer) != c4.paused_by_p3
    if cmd == 'CANCEL_PRINT':
        assert any(m.startswith('!! P3 %s' % jst) and 'print cancelled' in m for m in c4.msgs), c4.msgs
print('  P3 stop / P3 error -> cancel (red), on_p3_error: pause -> pause OK')
# the P3 wants to load but the hotend is too cold for extrusion (heaters off): red message + dialog (heat to the
# file's temperature or cancel), loading waits; heated again: the dialog closes and it loads
c5 = hostcore.Core({}, {'path': 1450., 'to_extruder': 1350., 'path_cal_id': 'p1'}); c5.on_p3_status(caps, 0.)
c5.on_print_start(['M109 S215'] + lines, 0.)
c5.pr.update({'target': 0., 'temp': 150., 'min_extrude': 170., 'printing': True})
c5.out_printer.clear()
c5.on_p3_status(dict(caps, state='loading'), 1.); c5.tick(1.)
assert c5.state == 'prepare' and 'CANCEL_PRINT' not in c5.out_printer and 'JOB_END' not in c5.out_p3, (c5.state, c5.out_printer)
assert any(m.startswith('P3: the P3 is ready to load, the nozzle has to be hot (target 0 C') for m in c5.msgs), c5.msgs
dlg = [l for l in c5.out_printer if 'action:prompt' in l]
assert any('Heat to 215 C|M104 S215|primary' in l for l in dlg) and any('Cancel print|CANCEL_PRINT|error' in l for l in dlg) \
    and dlg[-1].endswith('prompt_show"'), dlg
n = len(c5.out_printer); c5.tick(2.)
assert len(c5.out_printer) == n                         # shown once
js = [l for l in c5.out_p3 if l.startswith('JOB_HOST')]
assert js and 'HEAT=215 ASK=1' in js[-1], js                # the P3 screen asks too, with the file's temperature
c5.pr.update({'target': 215.}); c5.tick(3.); c5.tick(5.5)
assert c5.state == 'prepare' and not [l for l in c5.out_p3 if 'JOB_FEED' in l]     # still heating: nothing moves
c5.pr.update({'temp': 214.}); c5.tick(6.); c5.tick(7.5)
assert any(l == 'JOB_FEED LENGTH=23.0 SPEED=2.0' for l in c5.out_p3), c5.out_p3      # (this status has no encoder)
assert 'ASK=0' in [l for l in c5.out_p3 if l.startswith('JOB_HOST')][-1]
assert c5.state == 'loading' and 'RESPOND TYPE=command MSG="action:prompt_end"' in c5.out_printer, c5.out_printer
print('  P3 load with a cold hotend -> heat-or-cancel dialog, heated again -> loads OK')
# the print stops before it started (cancel while the P3 prepares): the P3 keeps the job, dialog restart / cancel;
# the same print started again goes on with it (no second JOB_START), another print is refused, Cancel cuts off
def gone_core():
    g = hostcore.Core({}, {'path': 1450., 'to_extruder': 1350., 'path_cal_id': 'p1'}); g.on_p3_status(dict(caps, state='idle'), 0.)
    g.pr.update({'filename': 'box.gcode', 'printing': True, 'target': 210., 'temp': 210.}); g.on_print_start(lines, 0.)
    g.on_p3_status(dict(caps, state='preparing'), 1.)
    return g
g = gone_core()
g.pr['printing'] = False; g.on_cancel(); g.tick(1.)
assert g.state == 'prepare' and g.gone and 'JOB_END' not in g.out_p3, (g.state, g.out_p3)
dlg = [l for l in g.out_printer if 'action:prompt' in l]
assert any('Restart print|SDCARD_PRINT_FILE FILENAME=box.gcode|primary' in l for l in dlg) \
    and any('Cancel|SPLICER_UNLOAD|error' in l for l in dlg), dlg
assert any(m.startswith('!! P3: the print stopped before it started') for m in g.msgs), g.msgs
n = len(g.out_printer); g.tick(2.); assert len(g.out_printer) == n          # shown once
starts = len([l for l in g.out_p3 if l.startswith('JOB_START')])
g.pr['printing'] = True; g.on_print_start(lines, 3.)
assert not g.gone and g.state == 'prepare' and len([l for l in g.out_p3 if l.startswith('JOB_START')]) == starts
assert 'RESPOND TYPE=command MSG="action:prompt_end"' in g.out_printer
print('  print stopped before it started -> dialog; same print again -> goes on with the prepared job')
g.pr['printing'] = False; g.on_cancel(); g.tick(4.)
try:
    g.on_print_start(lines[:-2], 5.); raise AssertionError('another print accepted')
except RuntimeError as e:
    assert 'differs' in str(e), e
g.tick(5.); assert g.gone_prompt                                            # the dialog again
g.cmd_unload()
assert g.state == 'unload_pending' and 'JOB_END' in g.out_p3 and not g.gone, (g.state, g.out_p3)
g.on_p3_status(dict(caps, state='ended'), 6.); g.tick(6.)
assert g.state == 'unload_wait', g.state
print('  another print refused, Cancel -> JOB_END and cut off')
# Cancel while the P3 still homes: it stops idle with an empty path (or it restarted): nothing to cut off
g = gone_core(); g.pr['printing'] = False; g.on_cancel(); g.tick(1.); g.cmd_unload()
assert g.state == 'unload_pending', g.state
g.on_p3_status(dict(caps, state='ending'), 2.); g.tick(2.); assert g.state == 'unload_pending', g.state
g.on_p3_status(dict(caps, state='idle'), 3.); g.tick(3.)
assert g.state == 'done' and 'JOB_CUTOFF' not in ' '.join(g.out_p3), (g.state, g.out_p3)
assert any('nothing to cut off' in m for m in g.msgs), g.msgs
print('  Cancel while the P3 prepares, P3 idle (ended before loading / restarted) -> done, no cut-off')
# a print that ended without SPLICER_PRINT_END (or a cancel the P3 finished by itself) leaves the link in a stale
# state: with the P3 job idle the next print starts anyway; with a P3 job still there it is refused
for stale in ('printing', 'cancelled', 'ending', 'unload_pending'):
    g = gone_core(); g._start_printing(); g.state = stale
    g.on_p3_status(dict(caps, state='idle'), 20.)
    n0 = len([l for l in g.out_p3 if l.startswith('JOB_START')])
    g.pr.update({'printing': True}); g.on_print_start(lines, 21.)
    assert g.state != stale and len([l for l in g.out_p3 if l.startswith('JOB_START')]) == n0 + 1, (stale, g.state)
    assert any('previous job is over (link state %s)' % stale in m for m in g.msgs), g.msgs
g = gone_core(); g._start_printing(); g.state = 'cancelled'; g.on_p3_status(dict(caps, state='ended'), 20.)
try:
    g.on_print_start(lines, 21.); raise AssertionError('started with a P3 job still there')
except RuntimeError as e:
    assert 'busy (cancelled)' in str(e), e
# the print completes without SPLICER_PRINT_END: the component calls on_print_end -> JOB_END
g = gone_core(); g._start_printing(); g.on_print_end()
assert g.state == 'ending' and 'JOB_END' in g.out_p3, (g.state, g.out_p3)
n0 = len(g.out_p3); g.on_print_end(); assert len(g.out_p3) == n0          # a second end (macro + complete): nothing
print('  stale link state with the P3 idle -> the next print starts; P3 job left -> refused; end once')
# the cancel was not seen (print failed within one status update): after start_grace the same dialog
g = gone_core()
g.pr['printing'] = False; g.on_p3_status(dict(caps, state='preparing'), 10.); g.tick(10.)
assert not g.gone
g.on_p3_status(dict(caps, state='preparing'), 16.); g.tick(16.)
assert g.gone and g.gone_prompt and g.state == 'prepare', (g.gone, g.state)
# a cancel while printing still ends the P3 job at once
g = gone_core(); g._start_printing(); g.on_cancel()
assert g.state == 'cancelled' and 'JOB_END' in g.out_p3
print('  missed cancel -> dialog after start_grace; cancel while printing -> JOB_END OK')
# the P3's cut-off waits for the tube to be unclamped: dialog once, SPLICER_PUSH confirms (JOB_PUSH_OUT)
u = hostcore.Core({}, {'path': 1450., 'to_extruder': 1350., 'path_cal_id': 'p1'})
u.on_p3_status(dict(caps, state='unloading', step='unclamp'), 1.); u.tick(1.); u.tick(1.5)
dlg = [l for l in u.out_printer if 'action:prompt' in l]
assert sum('prompt_begin' in l for l in dlg) == 1 and any('Tube unclamped: push out|SPLICER_PUSH|primary' in l for l in dlg), dlg
u.cmd_push(50.)
assert u.out_p3 == ['JOB_PUSH_OUT'] and u.out_printer[-1].endswith('prompt_end"'), (u.out_p3, u.out_printer[-1:])
u.on_p3_status(dict(caps, state='unloading', step='end'), 2.); u.tick(2.)
assert not u.unclamp_prompt
u.on_p3_status(dict(caps, state='unloading', step='unclamp'), 3.); u.tick(3.)
u.on_p3_status(dict(caps, state='idle', step='idle'), 4.); u.tick(4.)
assert not u.unclamp_prompt and u.out_printer[-1].endswith('prompt_end"')     # closed when the P3 goes on
print('  cut-off waits for the tube: dialog, SPLICER_PUSH -> JOB_PUSH_OUT OK')
print('core test OK')

# first piece too short for the P3: one-layer cuboid in the first filament
import core as _c
cc = _c.Core({'splice_offset': -30.}, {'scale': 0.91096})
cc.p3 = {'state': 'idle', 'path_cal_id': 'p1', 'capabilities': {'first_min': 142.2}}
pl = {'segments': [[1, 109.68], [2, 298.5]], 'first_tool': 0, 'diameters': {0: 1.75}, 'first_layer': 0.2}
m = cc.first_short(pl)
assert m and 'cuboid of 27 x 27 mm, 0.20 mm high' in m and 'filament 1 (T0, P3 input 1)' in m, m
assert cc.first_short({'segments': [[1, 300.], [2, 300.]], 'first_tool': 0}) is None
cc.cfg['lead'] = 60.
assert cc.first_short(pl) is None                       # a lead covers it
print("  first piece:", m[:90], "...")
print("first piece test OK")
# filament exchange: a second one before the first has resumed (another input ran out) keeps the print temperature
# and fan of the first: M109 to 215, not to the standby, at the end
cx = hostcore.Core({}, {'path': 1450., 'to_extruder': 1350., 'path_cal_id': 'p1'})
cx.state = 'printing'
cx.pr.update(temp=215., target=215., fan=0.5, paused=False)
def swj(n, stage, done=0):
    return {'swap': {'n': n, 'input': n, 'reason': 'runout', 'stage': stage, 'message': 'x', 'choices': [3]},
            'swap_done': done}
assert cx._tick_swap(swj(1, 'eject_wait'), 0.) and cx.swap['target'] == 215.
cx.pr.update(temp=150., target=150., paused=True)
cx._tick_swap(swj(2, 'eject_wait', 1), 1.)
assert cx.swap['n'] == 2 and cx.swap['paused'] and cx.swap['target'] == 215. and cx.swap['fan'] == 0.5, cx.swap
cx.out_printer.clear()
cx._tick_swap({'swap': None, 'swap_done': 2}, 2.)
assert 'M109 S215' in cx.out_printer and not any(l.startswith('PAUSE') for l in cx.out_printer), cx.out_printer
print('  exchange after exchange: back to 215 C, fan 0.5')
# a print cancelled during an exchange: the exchange dialog closes (its buttons would ask a P3 without exchange)
cy = hostcore.Core({}, {'path': 1450., 'to_extruder': 1350., 'path_cal_id': 'p1'})
cy.state = 'printing'
cy.pr.update(temp=215., target=215., fan=0.5, paused=False)
cy._tick_swap({'swap': {'n': 1, 'input': 3, 'reason': 'runout', 'stage': 'eject_wait', 'message': 'x',
                        'choices': []}, 'swap_done': 0}, 0.)
assert cy.swap and cy.swap['paused']
cy.out_printer.clear()
cy._end_job()
assert cy.swap is None and 'RESPOND TYPE=command MSG="action:prompt_end"' in cy.out_printer, cy.out_printer
assert any(l.startswith('M106') for l in cy.out_printer), cy.out_printer
print('  cancel during an exchange: dialog closed, fan back')
