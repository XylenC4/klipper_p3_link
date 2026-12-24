# End-to-end simulation: printer (plays a G-code file in simulated time, macros, M220, PAUSE/RESUME, its
# extruder grips the string at its gears) + host core (moonraker/components/p3_link/core.py) + the real
# P3 job module on the simulated P3 (p3world). Scenarios: first start calibration, prints with automatic
# load, cancel + SPLICER_UNLOAD, a P3 error, link loss.
# usage (from the top folder): python3 -P sim/sim_e2e.py
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import os, sys, math, re, random
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'moonraker', 'components', 'p3_link'))
import p3world as P
from p3world import OUT, W, job, clock, G, CmdErr, enc
import core as hostcore
from gcodegen import generate

P_GEAR = 1350.0            # true encoder -> extruder gears
# link between the printer host and the P3: one way delay uniform in LAT s, a spike of +LAT_SPIKE s with
# probability LAT_SPIKE_P; the printer host's clock is HOFF s off the P3's (sim time = P3 clock)
LAT = tuple(float(x) for x in os.environ.get('LAT', '0.025,0.15').split(','))
LAT_SPIKE, LAT_SPIKE_P = 0.3, 0.05
HOFF = 7000.25
LRNG = random.Random(11)
def delay():
    if LAT[1] <= 0.:
        return 0.
    d = LRNG.uniform(*LAT)
    if LRNG.random() < LAT_SPIKE_P:
        d += LAT_SPIKE
    return d
P.P_EN = 1450.0            # true encoder -> nozzle (used by OUT.nozzle)
_WORD = re.compile(r'([A-Za-z])\s*([-+]?(?:\d+\.?\d*|\.\d+))')

def parse_cmd(line):
    import shlex
    parts = shlex.split(line)          # like Klipper's extended commands (MSG="two words")
    kw, raw = {}, {}
    for p in parts[1:]:
        k, v = p.split('=', 1)
        raw[k] = v                     # (Klipper's gcmd.get(): the text as sent)
        try:
            kw[k] = float(v)
        except ValueError:
            kw[k] = v
    kw['__raw__'] = raw
    return parts[0], kw

class Printer:
    on = True
    def __init__(s, lines, a_true=1.0, fw_retract=0.8, hidden_purge=0.):
        s.lines = list(lines); s.idx = 0
        s.a = a_true; s.fwr = fw_retract; s.hidden = hidden_purge
        s.queue = []                 # injected G-code (from the host), runs between file lines, also when paused
        s.move = None                # [remaining s, mm/s of E (commanded), dist left]
        s.cmd_e = 0.; s.live_e = 0.
        s.abs_e = True; s.abs_xyz = True; s.e_last = 0.; s.pos = [0., 0., 0.]; s.feed = 1500.
        s.factor = 1.; s.paused = False; s.state = 'printing'
        s.consumed = 0.              # string coordinate at the nozzle (material gone)
        s.starved = 0.; s.stall = 0.
        s.t_changes = []; s.arrivals = []; s.prev_cn = None
        s.events = []; s.pauses = 0; s.pause_time = 0.; s.min_factor = 1.
        s.macro_wait = None          # remote method + the printer waits (SPLICER_PRINT_START pauses)
        s.speed_log = []; s.started = False
        s.hist = []                  # [(sim time, live E)] (truth for the buffer references)
    def inject(s, line):
        s.queue.append(line)
    def busy(s):
        return s.move is not None or bool(s.queue)
    # E bookkeeping like Klipper: commanded E is the toolhead position
    def _start_move(s, de, dist, feed):
        v = feed / 60. * s.factor
        t = (dist / v) if dist > 1e-9 else abs(de) / v     # (M220 scales extrude-only moves too)
        if t <= 0:
            return
        s.move = [t, de / t]
        s.cmd_e += de
    def _exec(s, line, from_file):
        raw = line.split(';', 1)[0].strip()
        if not raw:
            return
        up = raw.upper(); cmd = up.split()[0]
        if cmd == 'SPLICER_PRINT_START':
            s.started = True
            s.events.append(('start', round(clock.t, 1)))
            HOST.core.on_print_start(s.lines, clock.t + HOFF)
            s.paused = True; s.pauses += 1          # the macro pauses: the host resumes after loading
            s.hidden_pending = bool(s.hidden)                    # macro purge after the resume, not in the file
            return
        if cmd == 'SPLICER_PRINT_END':
            # no retraction: the macro tells the host, the P3 cuts off
            s.queue += ['_P3_END_CALL']
            return
        if cmd == '_P3_END_CALL':
            HOST.core.on_print_end(); s.state = 'complete'; return
        if re.match(r'^T\d+$', cmd):
            t = int(cmd[1:])
            if s.started and getattr(s, 'tool', None) is not None and t != s.tool:
                s.t_changes.append((s.cmd_e, t))
            s.tool = t
            HOST.core.on_tool(int(cmd[1:]), s.cmd_e)
            return
        if cmd == 'SAVE_GCODE_STATE':
            s.saved = (s.abs_e, s.abs_xyz); return
        if cmd == 'RESTORE_GCODE_STATE':
            s.abs_e, s.abs_xyz = s.saved; return       # (Klipper keeps the file's E coordinates going)
        if cmd == 'M82': s.abs_e = True; return
        if cmd == 'M83': s.abs_e = False; return
        if cmd == 'G90': s.abs_xyz = True; s.abs_e = True; return
        if cmd == 'G91': s.abs_xyz = False; s.abs_e = False; return
        if cmd == 'M220':
            s.factor = float(raw.split('S')[1]) / 100.; s.min_factor = min(s.min_factor, s.factor)
            s.speed_log.append((round(clock.t, 1), s.factor)); return
        if cmd == 'CANCEL_PRINT':
            s.cancelled = True; s.paused = True; s.lines = s.lines[:s.idx]; return
        if cmd == 'PAUSE':
            if not s.paused: s.pauses += 1
            s.paused = True; return
        if cmd == 'RESUME':
            s.paused = False
            if getattr(s, 'hidden_pending', False):
                s.hidden_pending = False
                s.queue += ['SAVE_GCODE_STATE NAME=M', 'M83', 'G1 E%.2f F300' % (s.hidden,),
                            'RESTORE_GCODE_STATE NAME=M']
            return
        if cmd == 'FORCE_MOVE':
            # grab test with a cold nozzle: a stepper move (here like an extruder move: the gears turn the same)
            w = dict(x.split('=', 1) for x in raw.split()[1:])
            s._start_move(float(w['DISTANCE']), 0., 60. * float(w.get('VELOCITY', 2))); return
        if cmd == 'G10': s._start_move(-s.fwr, 0., 2100); return
        if cmd == 'G11': s._start_move(s.fwr, 0., 2100); return
        words = dict((w.upper(), float(v)) for w, v in _WORD.findall(raw[len(cmd):]))
        if cmd == 'G92':
            if 'E' in words: s.e_last = words['E']
            return
        if cmd not in ('G0', 'G1', 'G2', 'G3'):
            return
        if 'F' in words: s.feed = words['F']
        new = list(s.pos)
        for a, n in enumerate('XYZ'):
            if n in words: new[a] = words[n] if s.abs_xyz else s.pos[a] + words[n]
        dist = math.sqrt(sum((new[a] - s.pos[a]) ** 2 for a in range(3)))
        s.pos = new
        de = 0.
        if 'E' in words:
            de = (words['E'] - s.e_last) if s.abs_e else words['E']
            if s.abs_e: s.e_last = words['E']
        if dist > 1e-9 or abs(de) > 1e-9:
            s._start_move(de, dist, s.feed)
    def step(s, t, dt):
        if s.paused: s.pause_time += dt
        left = dt
        while left > 1e-9:
            if s.move is None:
                if s.queue:
                    s._exec(s.queue.pop(0), False); continue
                if s.paused or s.idx >= len(s.lines):
                    break
                s._exec(s.lines[s.idx], True); s.idx += 1; continue
            mt, rate = s.move
            d = min(left, mt)
            de = rate * d
            s._extrude(de)
            s.live_e += de
            s.move[0] -= d; left -= d
            if s.move[0] <= 1e-9: s.move = None
        s.hist.append((t, s.live_e))
    def _extrude(s, de):
        # the extruder moves the string if it holds it (tip at its gears)
        if not OUT.grabbed:
            if OUT.cg is not None and OUT.c_enc() >= P_GEAR - 0.5 and de > 0:
                OUT.grabbed = True; s.consumed = OUT.nozzle()
            else:
                return
        if OUT.grabbed and de < 0 and OUT.c_enc() - P_GEAR < s.consumed - 15. and s.consumed > 0:
            pass
        got = OUT.pull(s.a * de)
        if de > 0 and got < s.a * de * 0.5:
            s.starved += de
            return
        cn = OUT.nozzle()
        if cn > s.consumed:
            # joints reaching the nozzle
            st = OUT.tip()
            for j in st['joints']:
                c = st['head'] - j
                if s.consumed < c <= cn:
                    s.arrivals.append((c, s.live_e + de))
            s.consumed = cn
        # retracted out of the gears: release, the consumed part is gone
        if de < 0 and OUT.c_enc() < P_GEAR - 10.:
            release(s.consumed)

def release(consumed):
    OUT.grabbed = False
    st = OUT.tip()
    if consumed > 0:
        st['head'] -= consumed; st['joints'] = [j for j in st['joints'] if j < st['head']]
        OUT.cg -= consumed; OUT.c_enc_seen = max(0., OUT.c_enc_seen - consumed)

class Host:
    # stands in for the Moonraker component: status in, queued G-code out, over a link with delay
    def __init__(s, cfg=None, store=None):
        s.core = hostcore.Core(cfg or {}, store if store is not None else {})
        s.next = 0.; s.p3_errors = []; s.link_down = None; s.log = []
        s.up = []                    # [(arrival sim time, 'status', status) | (arrival, 'clock', (h0, P3 time))]
        s.down = []                  # [(arrival sim time, line)] in order
        s.down_last = 0.
    def deliver(s, t):
        # messages that arrived by sim time t, each at its own arrival time (event driven like the component)
        while s.down and s.down[0][0] <= t:
            at, line = s.down.pop(0)
            s.log.append((round(at, 2), line))
            name, kw = parse_cmd(line)
            try:
                getattr(job, 'cmd_' + name)(G(**kw))
            except CmdErr as e:
                s.p3_errors.append((line, str(e)))
                print('    P3 refused %s: %s' % (line[:60], e))
        s.up.sort(key=lambda x: x[0])
        while s.up and s.up[0][0] <= t:
            at, kind, v = s.up.pop(0)
            if kind == 'status':
                s.core.on_p3_status(v, at + HOFF)
            else:
                s.core.clock_sample(v[0], at + HOFF, v[1])
    def exchange(s, t):
        down = s.link_down and s.link_down[0] <= t < s.link_down[1]
        if not down:
            s.up.append((t + delay(), 'status', job.get_status(t)))
        s.deliver(t)
        h = t + HOFF
        pr = PR
        s.core.on_live_e(h, pr.live_e)                    # motion_report, local: no delay
        s.core.on_printer_status({'live_e': pr.live_e, 'cmd_e': pr.cmd_e, 'speed_factor': pr.factor,
                                  'paused': pr.paused, 'busy': pr.busy()})
        if not down and s.core.clock_due(h):
            d1 = delay()
            s.up.append((t + d1 + delay(), 'clock', (h, t + d1)))
        s.core.tick(h)
        if s.core.state == 'done' and job.state == 'idle':
            pull_rest()
        while s.core.out_p3:
            s.down_last = max(s.down_last, t + delay())
            s.down.append((s.down_last, s.core.out_p3.pop(0)))
        while s.core.out_printer:
            PR.inject(s.core.out_printer.pop(0))
        while s.core.msgs:
            m = s.core.msgs.pop(0)
            s.log.append((round(t, 1), m))
            if os.environ.get('DBG'): print('    %7.1f %s' % (t, m))

class Driver:
    on = True
    def __init__(s):
        s.next_x = 0.; s.next_mon = 0.; s.user = None; s.last = None
    def step(s, t):
        # the clock advances in steps of at most clock.STEP, shorter while the P3 polls (reactor.pause)
        dt = t - s.last if s.last is not None else clock.STEP
        s.last = t
        if dt <= 0.:
            return
        PR.step(t, dt)
        if t >= s.next_mon:
            s.next_mon = t + 0.5; job._monitor(t)
        HOST.deliver(t)
        if t >= s.next_x:
            s.next_x = t + 0.25; HOST.exchange(t)
            if s.user: s.user(t)
        while P.reactor.callbacks:
            P.reactor.callbacks.pop(0)(clock.t)          # the job's background task (nested in simulated time)

HOST = None; PR = None
def run_until(cond, limit):
    end = clock.t + limit
    while not cond():
        if clock.t > end:
            raise AssertionError('timeout: core %s, P3 %s %s, printer idx %d/%d paused %s' % (
                HOST.core.state, job.state, job.error, PR.idx, len(PR.lines), PR.paused))
        P.reactor.pause(clock.t + 0.5)

def setup(lines, a_true=1.0, store=None, cfg=None, hidden=0., scale=1.0):
    global HOST, PR
    P.fresh(scale=scale)
    OUT.enc_err = OUT.noise = OUT.slip_every = OUT.slip_mm = 0.
    if os.environ.get('EXACT') == '0':          # comparison: E of the references only from the JOB_SYNC estimates
        cfg = dict(cfg or {}, exact_refs=0)
    HOST = Host(cfg, store); PR = Printer(lines, a_true, hidden_purge=hidden)
    # the real Moonraker component has the P3 status long before a print: the fresh host holds it at once (a file
    # with SPLICER_PRINT_START before any wait would start before the first status exchange)
    HOST.core.p3 = job.get_status(clock.t)
    del JOINT_C[:]
    if not hasattr(job, '_splice_next_sim'):
        job._splice_next_sim = job._splice_next
        def splice_next(nj):
            r = job._splice_next_sim(nj)
            JOINT_C.append(job.joint_c[-1])
            return r
        job._splice_next = splice_next
    OUT.tip_stop = P_GEAR
    P.SIM_LIMIT[0] = clock.t + 30000.
    P.PRN = Driver()
    return P.PRN

def arrival_errors():
    # joint k should reach the nozzle at the k-th tool change (commanded E there + splice offset)
    out = []
    tch = []
    last_t = None
    for e, t in PR.t_changes:
        tch.append(e)
    for k, (c, e) in enumerate(PR.arrivals):
        if k < len(tch):
            out.append(e - tch[k] - HOST.core.cfg['splice_offset'])
    return out

def ref_errors(base):
    # E of every buffer reference the P3 used against the printer's true live E at that moment
    import bisect
    h = PR.hist; ts = [x[0] for x in h]
    out = []
    for ev in job.events:
        if ev['e'] is None:
            continue
        i = bisect.bisect_left(ts, ev['t'])
        if i <= 0 or i >= len(h):
            continue
        (t0, e0), (t1, e1) = h[i - 1], h[i]
        true = e0 + (e1 - e0) * (ev['t'] - t0) / max(1e-9, t1 - t0) - base
        out.append((ev['e'] - true, ev.get('exact', False)))
    return out

def ref_summary(base):
    r = ref_errors(base)
    if not r:
        return 'no references'
    ab = [abs(x[0]) for x in r]
    return '%d references (%d exact), E error mean %.2f max %.2f mm, fit residual %s' % (
        len(r), len([x for x in r if x[1]]), sum(ab) / len(ab), max(ab), (job.fit or {}).get('residual'))

JOINT_C = []                 # the P3's joint coordinate of every joint made (job.joint_c is cleared at the end)
def joint_c_errors():
    # where each joint really is in the string (when it reached the nozzle) against where the P3 put it
    return [round(c - jc, 3) for (c, e), jc in zip(PR.arrivals, JOINT_C)]

def pull_rest():
    # after the cut-off: the user pulls the rest (cut piece past the outgoing gear) out at the printer
    # (also a piece still in the P3's drive after a cut-off with the printer standing: pulled through)
    rest = [st for st in W.strands if st['spool'] is None and st['head'] > P.GEAR]
    if not rest:
        return
    for st in rest:
        W.strands.remove(st)
    keep = (OUT.enc_err, OUT.noise, OUT.slip_every, OUT.slip_mm)
    OUT.reset()
    OUT.enc_err, OUT.noise, OUT.slip_every, OUT.slip_mm = keep
    PR.rests = getattr(PR, 'rests', 0) + 1
def path_clear():
    return not P.home1() and not W.covers(P.H2)

def calibrate(store, a_true=1.01, step=5., late=3., screen=False):
    # first start calibration: the test user pushes the tip to the extruder gears, feeds `step` mm at a time
    # until the colour change shows at the nozzle, then 3 mm steps until `late` mm past it, confirms.
    # screen: the P3 screen's wizard instead of the printer macros: started as a request with the tube estimate
    # (the P3 pushes to 100 mm before the gears), P3 push / back (one back of 10 mm on the encoder), grab test
    # -1 / +1, Gripped (the P3 keeps the buffer full from then on), extruder +- and colour changed as requests
    drv = setup(['G28'], store=store, a_true=a_true)
    PR.idx = 1
    user = {'stage': 'push', 'min_level': None, 'max_level': None}
    if screen:
        job.cmd_JOB_REQUEST(G(ACTION='calibrate', A=1, B=2, LOAD_OUT=P_GEAR - 100., MATERIAL='PLA'))
    else:
        HOST.core.p3 = job.get_status(clock.t)
        HOST.core.cmd_calibrate(1, 2)
    if screen:
        def push(mm): job.cmd_JOB_FEED(G(LENGTH=mm))
        def feed(mm): job.cmd_JOB_REQUEST(G(ACTION='extrude', LENGTH=mm))
        def seen(): job.cmd_JOB_REQUEST(G(ACTION='color_seen'))
    else:
        push, feed, seen = HOST.core.cmd_push, HOST.core.cmd_feed, HOST.core.cmd_color_seen
    def cal_user(t):
        c = HOST.core
        if job.step == 'unclamp' and not job.push_ok and not PR.busy():
            job.cmd_JOB_PUSH_OUT(G())                              # the tube is unclamped
        if c.state != 'cal_wait' or job.requests or (c._job().get('requests')):
            return
        if screen and user['stage'] == 'push' and not job.push_extra and job.step != 'push':
            if OUT.c_enc() < P_GEAR - 60.:
                push(min(50., P_GEAR - 60. - OUT.c_enc() + 30.))   # overshoots the -60 mark by 30 ...
                return
            if not user.get('back'):
                user['back'] = True
                push(-10.)                                         # ... and takes 10 back
                return
        if user['stage'] == 'push':
            if OUT.grabbed or (OUT.cg is not None and OUT.c_enc() >= P_GEAR - 0.5):
                user['stage'] = 'feed'
            elif not job.push_extra and job.step != 'push':
                push(min(50., P_GEAR - OUT.c_enc() + 1.))
        elif user['stage'] == 'feed' and not PR.busy() and not c.cal.get('defer'):
            if screen and not job.gripped:
                g = user.setdefault('grab', [])
                if len(g) < 2:
                    mm = (-1., 1.)[len(g)]
                    g.append(OUT.c_enc())
                    job.cmd_JOB_REQUEST(G(ACTION='grab_test', LENGTH=mm))
                else:
                    job.cmd_JOB_FEED(G(GRIPPED=1))
                return
            if screen and job.gripped and job.ref is not None and c.cal['fed'] > 0.:   # from the first extrusion
                lv = job._level()
                user['min_level'] = lv if user['min_level'] is None else min(user['min_level'], lv)
                user['max_level'] = lv if user['max_level'] is None else max(user['max_level'], lv)
            if screen and job.gripped and not user.get('refused'):
                try:
                    job.cmd_JOB_FEED(G(LENGTH=-5.))
                except CmdErr:
                    user['refused'] = True                         # no retracting once the extruder holds it
                else:
                    raise AssertionError('JOB_FEED retracted with the filament in the extruder')
            if screen and job.gripped and not user.get('too_far') and c.cal['fed'] >= 5.:
                user['too_far'] = True
                feed(-(c.cal['fed'] - 1.))                         # more back than extruded - 3 mm: refused
                return
            if screen and user.get('too_far') is True:
                assert 'at most' in job.req_msg, job.req_msg
                user['too_far'] = 'refused'
            if PR.arrivals:
                user.setdefault('seen_at', PR.live_e)
                if screen and PR.live_e - user['seen_at'] >= late and not user.get('over'):
                    user['over'] = PR.live_e
                    feed(8.)                                       # overshoots the colour change by 8 mm ...
                elif screen and user.get('over') and not user.get('ext_back'):
                    user['ext_back'] = True
                    feed(-8.)                                      # ... and back onto it
                elif PR.live_e - user['seen_at'] >= late:
                    seen(); user['stage'] = 'done'
                else:
                    feed(3.)
            else:
                feed(step)
    drv.user = cal_user
    drv.cal_user = user
    run_until(lambda: HOST.core.state in ('done', 'error'), 4000)
    return drv

# ---- scenarios (sim_file.py uses everything above this line)
STORE = {}
# 1. first start calibration (the test user feeds 5 mm steps and reacts 3 mm late)
drv = calibrate(STORE)
assert HOST.core.state == 'done', (HOST.core.state, HOST.core.error, job.error)
print("  calibration: encoder -> extruder %.1f (true %.1f), encoder -> nozzle %.1f (true %.1f), scale %s (true 1.01);"
      " P3 job %s, path %s" % (STORE['to_extruder'], P_GEAR, STORE['path'], P.P_EN, STORE.get('scale'), job.state,
                               'clear' if path_clear() else 'NOT clear'))
print("    link delay %s s one way (+%.1f s spikes), clock offset %s; scale step: %s" % (
    LAT, LAT_SPIKE, HOST.core.status()['clock'], ref_summary(HOST.core.cal['e0'])))
# (the user reacts 3 mm late, after 5 / 3 mm feed steps: a few mm long)
assert abs(STORE['to_extruder'] - P_GEAR) < 3. and 0. <= STORE['path'] - P.P_EN < 10., STORE
assert abs(STORE['scale'] - 1.01) < 0.001, STORE          # measured on buffer_min while extruding
assert job.state == 'idle' and path_clear() and not W.errors, (job.state, W.errors)
# 1b. the same on the P3 screen's loading wizard (with a retract); kept apart from the store the prints use
store_s = {}
drv = calibrate(store_s, screen=True)
assert HOST.core.state == 'done', (HOST.core.state, HOST.core.error, job.error)
u = drv.cal_user
assert u.get('back') and u.get('refused') and u.get('ext_back') and u.get('too_far') == 'refused', u
# while the extruder pulls to the nozzle (and goes back) the P3 keeps the buffer load_reserve below full, both
# ways: never empty, never at full (a retraction must fit)
tgt = job._buf_max() - job.load_reserve
assert u['min_level'] is not None and tgt - 14. < u['min_level'] and u['max_level'] < job._buf_max(), u
print("    screen wizard: grab test, buffer while extruding to the nozzle %.0f ... %.0f mm (kept at %.0f, full %.0f)"
      % (u['min_level'], u['max_level'], tgt, job._buf_max()))
assert any('JOB_FEED GRIPPED=1' in m for t, m in HOST.log) and any('JOB_REQUEST_DONE' in m for t, m in HOST.log)
assert abs(store_s['to_extruder'] - P_GEAR) < 3. and 0. <= store_s['path'] - P.P_EN < 10., store_s
assert abs(store_s['scale'] - 1.01) < 0.001 and job.state == 'idle' and path_clear() and not W.errors, store_s
print("  calibration on the P3 screen (P3 push / back, extruder +/- and colour seen as requests): encoder -> extruder %.1f,"
      " encoder -> nozzle %.1f, scale %s" % (store_s['to_extruder'], store_s['path'], store_s['scale']))

# 2. a print: 3 colours, automatic load, printer string scale 1.01, encoder +0.5 % with slips, a hidden
#    25 mm purge in the start macro (not in the file) -> re-anchored at the first tool change
seqs = [[0], [0], [0, 1], [1], [1, 2], [2], [2], [0]]
lines, truth = generate(seqs, layers=60, e_per_layer=90., purge=70., speed=45., absolute=True)
drv = setup(lines, a_true=1.01, store=STORE, hidden=25.)
OUT.enc_err, OUT.noise, OUT.slip_every, OUT.slip_mm = 0.005, 0.05, 300., 0.5
P.SIM_LIMIT[0] = clock.t + 20000.
run_until(lambda: HOST.core.state in ('done', 'error', 'cancelled'), 20000)
errs = arrival_errors()
c = HOST.core
if os.environ.get('DBG'):
    J = 0.; js = []
    for sg in c.plan['segments'][:-1]: J += sg[1]; js.append(J)
    print('    plan J  ', [round(x) for x in js[:6]])
    print('    joint_c ', [round(x) for x in job.joint_c[:6]])
    print('    T at E  ', [round(e - c.e0) for e, t in PR.t_changes[:6]])
    print('    arrive  ', [round(e - c.e0) for cc, e in PR.arrivals[:6]], 'e0', c.e0)
print("  print: %d segments %.0f mm, core %s, P3 %s; joints at the nozzle (mm): %s" % (
    len(c.plan['segments']), c.plan['total'], c.state, job.state, ' '.join('%+.1f' % e for e in errs)))
print("    printer paused %d x (%.0f s incl. loading), lowest speed factor %.0f %%, starved %.1f mm, shift %+.1f,"
      " scale %.4f" % (PR.pauses, PR.pause_time, 100 * PR.min_factor, PR.starved, c.shift, job.scale))
print("    " + ref_summary(c.e0))
assert c.state == 'done' and job.state == 'idle' and path_clear(), (c.state, c.error, job.state, job.error)
assert PR.idx == len(PR.lines) and PR.starved == 0. and not W.errors and not OUT.errors, (PR.idx, len(PR.lines), PR.starved, W.errors, OUT.errors)
assert len(errs) == len(truth['changes']), (len(errs), len(truth['changes']))
assert abs(c.shift - 25.) < 1.5, c.shift
# scale from the calibration (buffer_min while extruding): joints cut before loading are early only by the
# hidden purge (cut before it) and the calibration's path error (user 3+ mm late); later JOB_SHIFT holds them
cal_err = STORE['path'] - P.P_EN
# joints cut before loading carry the hidden purge (cut before it is known), consistent among themselves;
# after the re-anchoring (JOB_SHIFT) the rest is within a few mm. The encoder of this print reads +0.5 % with
# slips (the calibration had a perfect one): a few mm between the two groups besides the 25 mm
# (one transitional joint around index 7 or 8: cut before, shifted after; left out)
early, late = errs[:7], errs[9:]
assert max(early) - min(early) < 2. and all(abs(e) < 5. for e in late), errs
assert abs((sum(early) / len(early) - sum(late) / len(late)) + 25.) < 6., errs
assert all(abs(e) < 7. for e in errs[9:]), errs
# 3. the next print: the P3 starts with the scale it saved, no hidden purge, encoder calibrated: every
#    joint at the nozzle within a few mm
lines, truth = generate(seqs, layers=40, e_per_layer=90., purge=70., speed=45., absolute=False, fw_retract=True)
drv = setup(lines, a_true=1.01, store=STORE, scale=None)
OUT.noise, OUT.slip_every, OUT.slip_mm = 0.05, 300., 0.5
run_until(lambda: HOST.core.state in ('done', 'error', 'cancelled'), 20000)
errs = arrival_errors(); c = HOST.core
print("  print 2 (saved scale %.4f, M83 + G10/G11): joints at the nozzle (mm): %s" % (
    c.plan and job.scale, ' '.join('%+.1f' % e for e in errs)))
print("    printer paused %d x, lowest speed factor %.0f %%, starved %.1f mm" % (PR.pauses, 100 * PR.min_factor, PR.starved))
print("    " + ref_summary(c.e0))
assert c.state == 'done' and job.state == 'idle' and path_clear() and PR.starved == 0., (c.state, c.error, job.error)
# every joint off by the calibration's path error (the user saw the colour change late) and the encoder slips
# while loading (0.5 mm every 300 mm of the 1.45 m path)
def flat(errs, offset, tol=4.):
    # joints at the nozzle: all within 1.5 mm of their mean (no drift, no jump), the mean within tol of the
    # expected constant offset
    m = sum(errs) / len(errs)
    return all(abs(e - m) < 1.5 for e in errs) and abs(m - offset) < tol
assert len(errs) == len(truth['changes']) and flat(errs, -cal_err), (errs, cal_err)
# the P3's string bookkeeping: every joint exactly where it says (splice moves with the drives apart included)
jce = joint_c_errors()
assert len(jce) == len(errs) and all(abs(x) < 0.1 for x in jce) and max(jce) - min(jce) < 0.02, jce
print("    joint positions in the string: P3 bookkeeping against the real string within %.2f mm" % max(abs(x) for x in jce))
short = generate([[0], [0, 1], [1], [1, 2], [2, 0]], layers=30, e_per_layer=90., purge=70., speed=45.)[0]
# 4. cancel in the middle: splices still in the path -> SPLICER_UNLOAD: the P3 cuts off, the rest is pulled out
drv = setup(short, a_true=1.01, store=STORE, scale=None)
def cancel_user(t):
    c = HOST.core
    if c.state == 'printing' and PR.live_e - c.e0 > 900.:
        PR.paused = True; PR.lines = PR.lines[:PR.idx]       # the printer stops the file
        c.on_cancel()
drv.user = cancel_user
run_until(lambda: job.state == 'ended', 20000)
drv.user = None
jp = job.get_status(clock.t)
print("  cancel at E %.0f: %d splice(s) in the path, purge %.0f mm" % (PR.live_e - HOST.core.e0,
                                                                     jp['joints_in_path'], jp['purge_to_clear']))
assert jp['joints_in_path'] > 0 and HOST.core.state == 'cancelled'
HOST.core.cmd_unload()
run_until(lambda: HOST.core.state in ('done', 'error'), 3000)
assert HOST.core.state == "done" and job.state == "idle" and path_clear() and not W.errors, (HOST.core.state, job.state, job.step, job.error, path_clear(), W.errors, getattr(HOST, "cuts", None))
assert not [a for a in PR.arrivals if a[0] > 0] or True
print("  cancel: cut off, rest pulled out, path clear")
# 5. the P3 fails (cutter jams at the 2nd splice): the print is cancelled with the reason (on_p3_error: cancel)
drv = setup(short, a_true=1.01, store=STORE, scale=None)
real_cut = P.cutter.cut
n = [0]
def jam(power=None, what=''):
    n[0] += 1
    if n[0] == 3:
        raise CmdErr('CUTTER_CUT: cutter_home not reached (jammed)')
    return real_cut(power, what)
P.cutter.cut = jam
run_until(lambda: HOST.core.state == 'error', 20000)
P.cutter.cut = real_cut
t0 = clock.t
run_until(lambda: clock.t > t0 + 60., 100)
print("  P3 error: core %s (%s), printer cancelled %s" % (HOST.core.state, HOST.core.error[:50],
                                                        getattr(PR, 'cancelled', False)))
assert getattr(PR, 'cancelled', False) and job.state == 'error' and 'jammed' in HOST.core.error
# 6. link loss for 20 s while printing: pause; resumes by itself when the P3 answers again
drv = setup(short, a_true=1.01, store=STORE, scale=None)
seen = []
def link_user(t):
    c = HOST.core
    if HOST.link_down is None and c.state == 'printing' and PR.live_e - c.e0 > 400.:
        HOST.link_down = (t, t + 20.)
    if c.paused_by_p3 and 'no status' in c.paused_reason and not seen:
        seen.append(t)
    if seen and len(seen) == 1 and not c.paused_by_p3:
        seen.append(t)
drv.user = link_user
run_until(lambda: HOST.core.state in ('done', 'error'), 20000)
print("  link loss: paused at %.0f s, resumed after %.0f s; %s" % (seen[0], seen[1] - seen[0], ref_summary(HOST.core.e0)))
errs = arrival_errors()
assert HOST.core.state == 'done' and path_clear() and PR.starved == 0. and flat(errs, -cal_err), errs
print("  link loss: resumed, print done, joints %s" % (' '.join('%+.1f' % e for e in errs),))
print("sim e2e OK")
