# usage: python3 -P tests/test_swap_prep.py [kind ...]
# End-to-end (simulated printer, host core, P3 job): a spool runs out during the preparation (before the printer has
# loaded; it waits paused in SPLICER_PRINT_START). No pause, no standby: the dialog only.
#   prep_push: input 1 ends while the P3 pushes the tip towards the extruder -> exchange (cut, eject, load, splice
#     on), the push goes on, the printer loads, the print runs with the planned joints in place.
#   prep_back: the spool ends while the tip is pushed on, close to the load position: the P3 pulls the string back
#     first (the splice's push must not drive the free tip past the extruder gears), fills the buffer again, the
#     push and the loading go on after the exchange.
#   prep_load: the spool ends while the tip waits at the load position (the printer is taking it in: never pulled
#     back there) -> the exchange waits until the extruder holds the filament, then makes room through the loading
#     moves like while printing (still before the print: no pause).
#   prep_enc: the spool ends right at the start, the tip not yet in the outgoing drive (the case on the P3
#     2026-12-24: "encoder did not turn"): no cut, the whole string back out of the input, the new filament loaded
#     to home_1, the preparation starts over.
#   prep_home: the first spool ends while it is fed to home_1 (homing fails, its switch free): the rest goes back
#     out, the new filament is loaded to home_1, the preparation goes on (no job error).
#   prep_grip: as prep_back, but a joint is too close to the blade to pull the string back far enough -> the tip
#     goes on to the load position, the exchange waits for the grip as in prep_load.
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'sim'))
from gcodegen import generate

def world():
    src = open(os.path.join(HERE, '..', 'sim', 'sim_e2e.py')).read()
    g = {'__name__': 'sim_e2e_lib', '__file__': os.path.join(HERE, '..', 'sim', 'sim_e2e.py')}
    exec(compile(src.split('# ---- scenarios')[0], 'sim_e2e.py', 'exec'), g)
    return g

LAST = [None]
def run(kind):
    g = world()
    P, W = g['P'], g['P'].W
    # (prep_load / prep_grip: one long first piece, the next joint far behind the blade at the load position)
    # (prep_load / prep_grip: one colour, like a print whose spool is nearly empty: no planned joint near)
    seqs = [[0], [0], [0], [0, 1], [1], [1, 0], [0], [0], [0, 1], [1]] if kind == 'prep_push' else [[0]]
    far_ok = kind == 'prep_enc'
    lines, truth = generate(seqs, layers=50, e_per_layer=60.)
    store = {}
    g['calibrate'](store, a_true=1.01, step=2., late=0.)
    drv = g['setup'](lines, a_true=1.01, store=store, cfg={}, scale=None)
    PR, HOST, job, clock = g['PR'], g['HOST'], g['job'], g['clock']
    inp = P.inp
    ROD = -P.PARK - 40.
    def present(i):
        return any(st['spool'] == i and st['tail'] <= ROD <= st['head'] for st in W.strands)
    inp.btn_rods = [P.Btn(lambda i=i: present(i)) for i in range(8)]
    log = []
    ex = PR._exec
    def exec_(line, from_file):
        up = line.split(';', 1)[0].strip().upper()
        if not from_file and up.split() and up.split()[0] in ('M104', 'M109', 'M106', 'PAUSE', 'RESUME'):
            log.append((round(clock.t, 1), up))
        return ex(line, from_file)
    PR._exec = exec_
    st = {'stage': None, 'stages': [], 'at': None, 'pressed': [], 'host_states': [], 'msgs': []}
    def press(i):
        P.trigger_touch((i + 0.5) * inp.bar_width / inp.active, 450)
        st['pressed'].append((round(clock.t, 1), i + 1, job.swap and job.swap['stage']))
    def new_spool(i):
        for s in [s for s in W.strands if s['spool'] == i]:
            W.strands.remove(s)
        W.strands.append({'tail': -P.INF, 'head': ROD + 30., 'spool': i, 'joints': [], 'hot': 0.})
    saved = {}
    if kind == 'prep_home':
        orig = job.inp._home1_edge
        def failing(i, *a, **k):
            if st['at'] is None and job.cur == i:
                st['at'] = (round(clock.t, 1), job.state, HOST.core.state, 0, 0)
                W.spool(i)['tail'] = ROD + 1.          # the end passes the switch, home_1 is not reached
                raise P.CmdErr("INPUT %d: home_1 not reached within 600 mm" % (i + 1,))
            return orig(i, *a, **k)
        job.inp._home1_edge = failing
    def user(t):
        c = HOST.core
        c.pr.update(temp=215., target=215., fan=0.5)
        if not st['host_states'] or st['host_states'][-1] != c.state:
            st['host_states'].append(c.state)
        sw = job.swap
        if not job.gripped and not job.loaded:
            st['free_max'] = max(st.get('free_max', -1e9), job.inp.encoder.get_position())
        if sw is not None and not job.gripped:
            st['swap_free_max'] = max(st.get('swap_free_max', -1e9), job.inp.encoder.get_position())
        if st['at'] is None:
            trig = False
            if kind == 'prep_push':
                trig = job.state == 'preparing' and job.ref is not None and job.step == 'push' and job.cur == 0
            elif kind in ('prep_back', 'prep_grip'):
                trig = (job.state == 'preparing' and job.step == 'push' and job.ref is not None
                        and job.load_out_job - 60. < job.inp.encoder.get_position() < job.load_out_job - 20.)
            elif kind == 'prep_enc':
                trig = job.state == 'preparing' and job.tip_at_encoder is None and job.cur is not None \
                    and job.inp.encoder.get_position() < 0.5 and job.step == 'feed'
            elif kind == 'prep_load':
                trig = job.state == 'loading' and not job.gripped and c.state == 'loading'
            nj = job._next_joint()
            far = ((nj[0] - job._blade_c() if nj else 1e9) > 180. or far_ok) and job.splice_started is None
            if trig and far:
                st['at'] = (round(t, 1), job.state, c.state, round(job._enc()), len(job.joint_c))
                st['enc0'] = job._enc()
                if kind == 'prep_grip':
                    saved['slack'] = job._swap_back_slack
                    job._swap_back_slack = lambda: 0.   # (a joint just ahead of the blade: no pulling back)
                W.spool(job.cur)['tail'] = ROD + 1.
            return
        if saved and job.gripped:
            job._swap_back_slack = saved.pop('slack')
        if sw is None:
            if st['stages'] and 'done_at' not in st:
                st['done_at'] = (round(t, 1), job.state, c.state, round(job._enc()))
            return
        st['prep'] = st.get('prep', sw.get('prep'))
        if sw.get('wait_grip'):
            st['waited_grip'] = True
        if sw['stage'] != st['stage']:
            if sw['stage'] == 'cut':
                st['cut_gripped'] = job.gripped
            st['stage'] = sw['stage']
            st['stages'].append(sw['stage'])
            st['wait_from'] = t
            st['msgs'].append(sw['message'])
        if t - st['wait_from'] < 3.:
            return
        i = sw['input']
        if sw['stage'] == 'eject_wait':
            c.cmd_swap(0, 'eject')                         # Mainsail dialog
            st['wait_from'] = t
        elif sw['stage'] == 'eject_failed':
            c.cmd_swap(0, 'skip')
            st['wait_from'] = t
        elif sw['stage'] == 'load_wait':
            if t - st['wait_from'] < 20.:
                return
            if not present(i):
                new_spool(i)
            press(i)                                       # the P3 screen
            st['wait_from'] = t
    drv.user = user
    g['P'].SIM_LIMIT[0] = clock.t + 60000.
    try:
        g['run_until'](lambda: HOST.core.state in ('done', 'error', 'cancelled'), 60000)
    except AssertionError:
        print('    HANG: link %s load %s, job %s gripped %s, swap %s' % (HOST.core.state, HOST.core.load, job.state,
                                                                       job.gripped, job.swap and job.swap['stage']))
        for t, m in HOST.log[-25:]:
            print('      %.1f %s' % (t, m[:150]))
        raise
    LAST[0] = (HOST, job, st)
    return g, HOST.core, job, PR, st, log

def check(kind):
    g, c, job, PR, st, log = run(kind)
    W = g['P'].W
    print('  %s: runout at %s, stages %s' % (kind, st['at'], ' > '.join(st['stages'])))
    print('    exchange over at %s, link states %s' % (st.get('done_at'), ' > '.join(st['host_states'])))
    print('    printer commands from the link: %s' % (log,))
    assert c.state == 'done', (c.state, c.error, job.state, job.error, st)
    assert not W.errors, W.errors
    assert st['at'] and st.get('prep'), st
    if kind in ('prep_enc', 'prep_home'):
        assert 'cut' not in st['stages'] and 'splice' not in st['stages'] and 'eject' in st['stages'] \
            and 'load' in st['stages'] and not job.swap_c, (st['stages'], job.swap_c)
        print('    the whole string out, loaded again; print done')
        return
    assert 'cut' in st['stages'] and 'splice' in st['stages'] and 'eject_wait' in st['stages'], st['stages']
    cmds = [x[1] for x in log]
    gears = c.store['to_extruder']
    print('    free tip at most %.1f mm past the encoder (during the exchange %.1f), the gears at %.1f'
          % (st.get('free_max', 0.), st.get('swap_free_max', 0.), gears))
    # (the loading's own push into the gears: ~12 mm past them)
    assert st.get('free_max', 0.) < gears + 15., (st, gears)
    if kind in ('prep_load', 'prep_grip'):
        assert st.get('cut_gripped'), st                 # cut only once the extruder held the filament
    else:
        assert st.get('swap_free_max', 0.) < gears and not st.get('cut_gripped'), (st, gears)
    sc = list(job.swap_c)
    arr = PR.arrivals
    PR.arrivals = [a for a in arr if not any(abs(a[0] - x) < 10. for x in sc)]
    errs = g['arrival_errors']()
    print('    exchange joints %s, joints at the nozzle (E error): %s' % (sc, ' '.join('%+.1f' % e for e in errs)))
    assert len(sc) == 1 and max([abs(e) for e in errs] or [0.]) < 6., (sc, errs)
    if kind in ('prep_load', 'prep_grip'):
        # cut once the extruder held the filament (room from the loading moves), still before the print
        assert st.get('waited_grip') and 'room' in st['stages'], st
        assert not any('back first' in (m or '') for m in st['msgs']), st['msgs']
    else:
        assert not st.get('waited_grip'), st
    assert 'M104 S150' not in cmds and not any(x.startswith('M106') for x in cmds), cmds    # no standby
    if kind == 'prep_back':
        assert any('back first' in (m or '') for m in st['msgs']), st['msgs']

for kind in sys.argv[1:] or ('prep_home', 'prep_enc', 'prep_push', 'prep_back', 'prep_load', 'prep_grip'):
    check(kind)
print('swap prep test OK')
