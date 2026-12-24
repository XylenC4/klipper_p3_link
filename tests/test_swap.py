# usage: python3 -P tests/test_swap.py
# End-to-end (simulated printer, host core, P3 job): filament exchange while printing.
#   runout: the feeding input's spool ends (its presence switch goes free) -> the P3 stops feeding, makes room, cuts,
#     parks; the printer pauses, the nozzle goes to standby with the part fan full until it is there, fan back; the
#     user presses the input on the P3 screen (eject the rest), inserts a new spool, loads it from the printer's
#     dialog (SPLICER_SWAP ACTION=load); the P3 splices it on, the nozzle heats again, RESUME, the print finishes
#     with the planned joints where they belong.
#   manual: an input that does not feed is pressed on the P3 screen: the print pauses, the input is ejected, new
#     filament inserted and pressed again; the print goes on and its next splice homes the new filament.
#   eject failed: nothing comes back to the switch -> retry offered, 'taken out by hand' (skip) goes on.
#   use_cut: the feeding input runs out; the user presses another input (a new spool in input 3) instead: its
#     filament is spliced on and takes all pieces of input 1 from now on.
#   (the kinds above with swap_mode pause and the P3's swap_auto off: the pause and the presses)
#   slow_cut: the default (swap_mode slow, the P3's swap_auto): the feeding input runs out far from a planned cut ->
#     no pause, the print goes on at 10 % (M220 S10) from the cut; the P3 drives the rest out by itself, the user only
#     inserts a new spool (no press: it loads after 2 s), the P3 splices it on, full speed again, the print finishes.
#   slow_low: as slow_cut, but the buffer gets down to swap_reserve before the user is there: the usual pause
#     (standby, reheat, RESUME) after all.
#   slow_match: as slow_cut with swap_match 1: input 3 has the colour and material of input 1 in the file's slots
#     (input 2 the same colour, another material): when input 1 runs out the link takes input 3 at once (no user):
#     it takes input 1's pieces, the print goes on. At the print start the link asks (printer dialog + P3 screen):
#     input 1 -> input 3 (input 2: other material, input 4: same filament, no filament at its switch); answered on
#     the P3 screen (Acknowledge): the P3 homes input 3 while it prepares.
#   match_abort: the same question answered with Abort: the print is cancelled, the P3 starts no job.
#   park_use / park_merge: input 2's spool ends while it is cut and parked at a splice switch-over (runout detection
#     through the splice): the exchange starts right after the splice, no cut; the user chooses input 3 (a new
#     spool: its next splice homes it) or input 1, the one feeding (input 2's pieces merge into it: those joints go).
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'sim'))
from gcodegen import generate

def world():
    src = open(os.path.join(HERE, '..', 'sim', 'sim_e2e.py')).read()
    g = {'__name__': 'sim_e2e_lib', '__file__': os.path.join(HERE, '..', 'sim', 'sim_e2e.py')}
    exec(compile(src.split('# ---- scenarios')[0], 'sim_e2e.py', 'exec'), g)
    return g

PRINT_T = 215.                 # (the generated file's M104 / M109)

def run(kind):
    g = world()
    P, W = g['P'], g['P'].W
    lines, truth = generate([[0], [0], [0], [0, 1], [1], [1, 0], [0], [0], [0, 1], [1]], layers=50, e_per_layer=60.)
    lines = list(lines) + ['; filament_colour = #1a1a1a;#1A1A1A;#1A1A1A;#1a1a1a',
                           '; filament_type = PLA;PETG;PLA;PLA']
    store = {}
    g['calibrate'](store, a_true=1.01, step=2., late=0.)
    slow = kind.startswith('slow')
    cfg = {} if kind == 'slow_cut' else {'swap_match': 1} if kind in ('slow_match', 'match_abort') else {'swap_reserve': 90.} if kind == 'slow_low' else {'swap_mode': 'pause'}
    drv = g['setup'](lines, a_true=1.01, store=store, cfg=cfg, scale=None)
    PR, HOST, job, clock = g['PR'], g['HOST'], g['job'], g['clock']
    job.swap_auto = slow
    inp = P.inp
    ROD = -P.PARK - 40.                       # the presence switches, before the park position
    def present(i):
        return any(st['spool'] == i and st['tail'] <= ROD <= st['head'] for st in W.strands)
    inp.btn_rods = [P.Btn(lambda i=i: present(i)) for i in range(8)]
    # printer: nozzle temperature and part fan from the G-code the host sends
    pr = {'temp': PRINT_T, 'target': PRINT_T, 'fan': 0.5, 'log': []}
    ex = PR._exec
    def exec_(line, from_file):
        up = line.split(';', 1)[0].strip().upper()
        w = up.split()
        if w and w[0] in ('M104', 'M109', 'M106', 'M107'):
            pr['log'].append((round(clock.t, 1), up, round(pr['temp'], 1), PR.paused))
            if w[0] in ('M104', 'M109'):
                pr['target'] = float(w[1][1:])
                if w[0] == 'M109':
                    pr['temp'] = pr['target']          # (waits until it is there)
            elif w[0] == 'M106':
                pr['fan'] = float(w[1][1:]) / 255.
            else:
                pr['fan'] = 0.
            if not from_file:
                return
        if w and w[0] == 'CANCEL_PRINT':
            pr['log'].append((round(clock.t, 1), 'CANCEL', None, PR.paused))
        if w and w[0] == 'M220':
            pr.setdefault('speed', []).append((round(clock.t, 1), int(float(w[1][1:])), job.swap and job.swap['stage']))
        if up.startswith('RESPOND') and 'ACTION:PROMPT_BEGIN' in up:
            pr['log'].append((round(clock.t, 1), 'DIALOG', None, PR.paused))
        return ex(line, from_file)
    PR._exec = exec_
    st = {'stage': None, 'pressed': [], 'stages': [], 'at': None, 'paused_at': None, 'resumed': None,
          'fan_full': None, 'fan_back': None}
    far = kind in ('runout_cut', 'manual_cut', 'use_cut', 'slow_cut', 'slow_low', 'slow_match')          # far from the next planned cut: the exchange cuts itself
    def press(i):
        P.trigger_touch((i + 0.5) * inp.bar_width / inp.active, 450)
        st['pressed'].append((round(clock.t, 1), i + 1, job.swap and job.swap['stage']))
    def new_spool(i, stuck=False):
        # the user takes the rest out (also one left behind) and inserts a new spool up to the drive
        for s in [s for s in W.strands if s['spool'] == i]:
            W.strands.remove(s)
        W.strands.append({'tail': -P.INF, 'head': ROD + 30., 'spool': i, 'joints': [], 'hot': 0.})
    last = [0.]
    def user(t):
        c = HOST.core
        if c.state == 'match_ask' and 'asked' not in st:
            st.setdefault('ask_seen', t)
            if t - st['ask_seen'] < 3.:
                return                                     # (the user reads it)
            st['asked'] = (round(t, 1), job.state, job.match_ask, any(x[1] == 'DIALOG' for x in pr['log']))
            # answered on the P3 screen (its request reaches the link)
            job.cmd_JOB_REQUEST(P.G(ACTION='match_abort' if kind == 'match_abort' else 'match_ok'))
            return
        if 'asked' in st and 'spares' not in st and job.state == 'loading':
            st['spares'] = (list(job.spares), [i + 1 for i in range(4) if job.inp.inputs[i]['homed']])
        # nozzle: 2 C/s towards the target, 4 C/s down with the fan full
        dt, last[0] = t - last[0], t
        if pr['temp'] > pr['target']:
            pr['temp'] = max(pr['target'], pr['temp'] - (4. if pr['fan'] > 0.9 else 1.) * dt)
        elif pr['temp'] < pr['target']:
            pr['temp'] = min(pr['target'], pr['temp'] + 2. * dt)
        c.pr.update(temp=pr['temp'], target=pr['target'], fan=pr['fan'])
        if pr['fan'] > 0.99 and st['fan_full'] is None:
            st['fan_full'] = (round(t, 1), round(pr['temp'], 1))
        if st['fan_full'] and st['fan_back'] is None and pr['fan'] < 0.99:
            st['fan_back'] = (round(t, 1), round(pr['temp'], 1), pr['fan'])
        st['swap_c'] = list(job.swap_c)
        sw = job.swap
        if 'use' in st and sw is None and 'segs_after' not in st:
            st['segs_after'] = ([x[0] for x in job.segments], job.joints_made, job.cur)
        if PR.paused and sw and st['paused_at'] is None:
            st['paused_at'] = (round(t, 1), sw['stage'], round(PR.live_e))
        if st['paused_at'] and not PR.paused and st['resumed'] is None and job.swap is None:
            st['resumed'] = (round(t, 1), round(PR.live_e), round(pr['temp']))
        if kind in ('park_use', 'park_merge') and st['at'] is None and job.splice_started is not None \
                and job.cur == 1 and PR.live_e > 900.:
            # a splice 2 -> 1 runs: input 2's spool ends just past its switch (the cut parks its rest)
            st['at'] = round(PR.live_e)
            st['segs_before'] = [x[0] for x in job.segments]
            W.spool(1)['tail'] = ROD + 1.
            return
        if sw is None:
            if kind in ('park_use', 'park_merge'):
                return
            # start the exchange once the print runs a while on input 1 (input 2 not feeding for 'manual')
            nj = job._next_joint()
            R = nj[0] - job._blade_c() if nj else 1e9
            if st['at'] is None and c.state == 'printing' and PR.live_e > 900. and job.cur == 0 and job.loaded \
                    and job.splice_started is None and (R > 180. or not far):
                st['at'] = round(PR.live_e)
                if kind in ('runout', 'skip', 'runout_cut', 'use_cut', 'slow_cut', 'slow_low', 'slow_match'):
                    s = W.spool(0)
                    s['tail'] = ROD + 1.                  # the spool's end just past the presence switch
                    if kind == 'skip':
                        st['stuck'] = s
                else:
                    press(0 if kind == 'manual_cut' else 1)
            return
        if sw['stage'] != st['stage']:
            st['stage'] = sw['stage']
            st['stages'].append(sw['stage'])
            st['wait_from'] = t
        if t - st['wait_from'] < 3.:
            return                                         # (the user reads the dialog)
        i = sw['input']
        if kind in ('use_cut', 'park_use', 'park_merge') and sw['stage'] in ('eject_wait', 'load_wait') \
                and 'use' not in st:
            st['use'] = (round(t, 1), sw['stage'], i + 1, sw['cut'], job.splice_started is not None)
            if kind == 'park_merge':
                press(0)                                   # the input that feeds
            else:
                new_spool(2)
                press(2)
            st['wait_from'] = t
            return
        if slow:
            if sw['stage'] in ('eject_wait', 'eject_failed'):
                st['slow_wait'] = sw['stage']              # (should not happen: the P3 drives the rest out itself)
            if sw['stage'] != 'load_wait':
                return
        if sw['stage'] == 'eject_wait':
            if kind == 'skip' and 'stuck' in st:
                # the rest got stuck: the drive turns, nothing moves (taken out of the drive's reach)
                stuck = st.pop('stuck')
                stuck.update(tail=-3. * P.INF, head=-2. * P.INF, joints=[])   # (the drive turns, nothing comes)
            press(i)
            st['wait_from'] = t
        elif sw['stage'] == 'eject_failed':
            HOST.core.cmd_swap(0, 'skip')                  # taken out by hand (Mainsail dialog)
            st['wait_from'] = t
        elif sw['stage'] == 'load_wait':
            if t - st['wait_from'] < (20. if kind == 'slow_cut' else 120. if kind == 'slow_low' else 40.):
                return                                     # (fetches the new spool)
            if slow:
                if kind == 'slow_match':
                    st['user_needed'] = True               # (the link should have chosen input 3 already)
                    return
                if not present(i):
                    new_spool(i)                           # (inserted only: it loads by itself)
                return
            if not present(i):
                new_spool(i)
            if kind in ('runout', 'runout_cut'):
                HOST.core.cmd_swap(0, 'load')              # Mainsail dialog button
            else:
                press(i)
            st['wait_from'] = t
    drv.user = user
    g['P'].SIM_LIMIT[0] = clock.t + 60000.
    g['run_until'](lambda: HOST.core.state in ('done', 'error', 'cancelled') or (
        kind == 'match_abort' and 'asked' in st and HOST.core.state == 'idle'), 60000)
    return g, HOST.core, job, PR, st, pr

def check(kind):
    g, c, job, PR, st, pr = run(kind)
    W = g['P'].W
    if kind == 'match_abort':
        print('  %s: asked %s' % (kind, st.get('asked')))
        cancel = [x for x in pr['log'] if x[1] == 'CANCEL']
        print('    link %s, P3 job %s, P3 question %s, cancel sent %s' % (c.state, job.state, job.match_ask, cancel))
        assert st.get('asked') and st['asked'][2] and c.state == 'idle' and job.state == 'idle' \
            and not job.match_ask and cancel and not PR.arrivals, (c.state, job.state, job.match_ask, cancel)
        return st
    assert c.state == 'done', (c.state, c.error, job.state, job.error, st)
    assert not W.errors, W.errors
    assert job.swap is None
    if kind.startswith('slow'):
        return check_slow(kind, g, c, job, PR, st, pr)
    log = pr['log']
    print('  %s at E %s: stages %s' % (kind, st['at'], ' > '.join(st['stages'])))
    print('    paused %s, resumed %s, presses %s' % (st['paused_at'], st['resumed'], st['pressed']))
    print('    nozzle/fan: %s' % ([x for x in log if x[1] != 'DIALOG'],))
    assert st['paused_at'] and st['paused_at'][1] not in ('start', 'room', 'splice_first'), st['paused_at']
    assert st['resumed'] and abs(st['resumed'][2] - PRINT_T) < 1., st['resumed']
    cmds = [x[1] for x in log]
    assert 'M104 S150' in cmds and 'M109 S215' in cmds, cmds
    assert cmds.index('M104 S150') < len(cmds) - 1 - cmds[::-1].index('M109 S215')   # (reheated after the standby)
    # (heats back while the P3 loads / splices the new filament: M104 to the print temperature before the M109)
    i150 = cmds.index('M104 S150')
    if 'load' in st['stages'] or 'splice' in st['stages']:
        assert 'M104 S215' in cmds[i150:len(cmds) - 1 - cmds[::-1].index('M109 S215')], cmds
        print('    heated back during %s' % ('load' if 'load' in st['stages'] else 'splice'))
    # (fan back at standby; an exchange answered before the nozzle got there: back at the resume)
    assert st['fan_full'] and st['fan_back'] and (st['fan_back'][1] <= 153.5 or 'use' in st) \
        and abs(st['fan_back'][2] - 0.5) < 0.01, (st['fan_full'], st['fan_back'])
    assert any(x[1] == 'DIALOG' for x in log)
    # the exchange's joint (same colour, not in the plan) reaches the nozzle too: the planned ones without it
    sc = st.get('swap_c') or []
    arr = PR.arrivals
    PR.arrivals = [a for a in arr if not any(abs(a[0] - c) < 10. for c in sc)]
    print('    exchange joints %s, %d of %d arrivals' % (sc, len(PR.arrivals), len(arr)))
    errs = g['arrival_errors']() if kind != 'park_merge' else []
    g_errs[0] = errs
    print('    joints at the nozzle (E error): %s' % (' '.join('%+.1f' % e for e in errs),))
    if kind != 'park_merge':
        assert errs and max(abs(e) for e in errs) < 6., errs
    if kind in ('use_cut', 'park_use', 'park_merge'):
        return check_use(kind, c, job, st, sc, arr)
    if kind in ('runout_cut', 'manual_cut'):
        assert 'splice_first' not in st['stages'], st['stages']
    if kind == 'manual_cut':
        assert 'eject_wait' not in st['stages'], st['stages']        # (asked by a press: ejected at once)
    if kind in ('runout', 'skip', 'runout_cut', 'manual_cut'):
        if 'splice_first' in st['stages']:
            # the planned splice came first: no joint of its own, no cut by the exchange
            assert not sc and 'cut' not in st['stages'] and 'splice' not in st['stages'], (sc, st['stages'])
        else:
            assert len(sc) == 1 and len(arr) == len(PR.arrivals) + 1, (sc, len(arr), len(PR.arrivals))
            assert 'cut' in st['stages'] and 'splice' in st['stages'], st['stages']
    else:
        assert 'cut' not in st['stages'] and 'splice' not in st['stages'], st['stages']
    if kind == 'skip':
        assert 'eject_failed' in st['stages'], st['stages']
    return st

def check_slow(kind, g, c, job, PR, st, pr):
    sp = pr.get('speed') or []
    print('  %s at E %s: stages %s' % (kind, st['at'], ' > '.join(st['stages'])))
    print('    speed factors %s' % ([x for x in sp if x[2] is not None] + [x for x in sp if x[2] is None][-2:],))
    print('    paused %s, resumed %s, presses %s' % (st['paused_at'], st['resumed'], st['pressed']))
    if os.environ.get('SLOW_LOG'):
        for t, m in g['HOST'].log:
            if 'exchange' in m or 'speed' in m or 'spliced' in m or 'ran out' in m or 'paused' in m:
                print('      %.1f %s' % (t, m[:140]))
    assert not st['pressed'] and 'slow_wait' not in st, (st['pressed'], st.get('slow_wait'))
    assert 'cut' in st['stages'] and 'eject' in st['stages'] and 'load' in st['stages'] \
        and 'splice' in st['stages'], st['stages']
    assert any(x[1] == 10 and x[2] is not None for x in sp), sp
    after = [x for x in sp if x[0] > max(y[0] for y in sp if y[1] == 10)]
    assert after and after[-1][1] >= 90, sp                 # (full speed again after the exchange)
    if kind != 'slow_low':
        assert st['paused_at'] is None, st['paused_at']
    else:
        assert st['paused_at'] and st['resumed'] and abs(st['resumed'][2] - PRINT_T) < 1., (st['paused_at'], st['resumed'])
    if kind == 'slow_match':
        print('    asked %s' % (st.get('asked'),))
        print('    spares %s (homed inputs %s)' % st.get('spares', (None, None)))
        a = st.get('asked')
        assert a and a[1] == 'idle' and a[3] and a[2]['rows'] == [{'input': 1, 'colour': '#1A1A1A', 'material': 'PLA',
                                                                    'with': [3]}] and a[2]['empty'] == [4], a
        assert st.get('spares') and st['spares'][0] == [2] and 3 in st['spares'][1], st.get('spares')
        print('    substitutions %s, link: %s' % (job.subst, [m for t, m in g['HOST'].log if 'same filament' in m]))
        assert job.subst == {0: 2} and 'user_needed' not in st, (job.subst, st.get('user_needed'))
    sc = st.get('swap_c') or []
    arr = PR.arrivals
    PR.arrivals = [a for a in arr if not any(abs(a[0] - x) < 10. for x in sc)]
    errs = g['arrival_errors']()
    print('    exchange joints %s, joints at the nozzle (E error): %s' % (sc, ' '.join('%+.1f' % e for e in errs)))
    assert len(sc) == 1 and errs and max(abs(e) for e in errs) < 6., (sc, errs)
    return st

def check_use(kind, c, job, st, sc, arr):
    print('    chosen: %s, substitutions %s' % (st.get('use'), job.subst))
    assert st.get('use') and 'eject' not in st['stages'], st     # (the rest of the old filament stays)
    if kind == 'use_cut':
        assert st['use'][3] and job.subst == {0: 2}, (st['use'], job.subst)
        assert len(sc) == 1 and 'splice' in st['stages'], (sc, st['stages'])
        # every piece of input 1 after the exchange comes from input 3, input 3 feeds
        segs, k0, cur = st['segs_after']
        assert cur == 2 and segs[k0] == 2 and 0 not in segs[k0:] and 2 in segs[k0 + 1:], st['segs_after']
        print('    pieces after the exchange: %s' % (''.join(str(x + 1) for x in segs[k0:]),))
    else:
        # requested right after the splice switch-over that cut input 2 (detected during it), no cut
        assert not st['use'][3] and not st['use'][4] and st['use'][2] == 2, st['use']
        assert not sc and 'cut' not in st['stages'] and 'splice' not in st['stages'], (sc, st['stages'])
        want = 2 if kind == 'park_use' else 0
        assert job.subst == {1: want}, job.subst
        segs, k0, cur = st['segs_after']
        assert 1 not in segs[k0 + 1:] and cur == 0, st['segs_after']
        print('    pieces before %s, after %s' % (''.join(str(x + 1) for x in st['segs_before']),
                                                ''.join(str(x + 1) for x in segs)))
        if kind == 'park_merge':
            assert len(segs) < len(st['segs_before']) and set(segs[k0:]) == {0}, st['segs_after']
        else:
            assert 2 in segs[k0 + 1:], st['segs_after']
    errs = g_errs[0]
    if kind != 'park_merge':
        assert errs and max(abs(e) for e in errs) < 6., errs
    return st

g_errs = [None]
for kind in sys.argv[1:] or ('slow_cut', 'slow_low', 'slow_match', 'match_abort', 'runout', 'runout_cut', 'manual', 'manual_cut', 'skip', 'use_cut', 'park_use',
                             'park_merge'):
    check(kind)
print('swap test OK')
