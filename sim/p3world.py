# Simulated P3 for offline tests: the real host modules of klipper_p3_CM3 (p3_inputs, p3_splice, p3_job)
# on fake Klipper objects, a filament path model (strands, cut, splice in the hot core), the buffer loop
# with its switches, a filament encoder with configurable errors (scale, noise, slips) and a simulated clock.
# A printer model is plugged in as PRN (an object with .on and .step(t)).
# The P3 modules come from klippy/extras of klipper_p3_CM3 (a checkout next to this repository, or P3_EXTRAS=<dir>).
#
# This file may be distributed under the terms of the GNU GPLv3 license.
# Path coordinate x = mm past the home_1 trigger. Filament = strands [tail, head]; an input's strand is
# tied to its spool (tail -inf). The ingoing drive moves the selected input's strand, the outgoing drive
# every strand at its gear. Cut at the blade splits a strand (kerf), a strand pushed into a heated piece
# in the core merges (joint), any other collision or a drive pulling against the other one is an error.
import sys, os, types, importlib, math
sys.path.append(os.path.dirname(os.path.abspath(__file__)))
import random, faulthandler
if os.environ.get("HANG"): faulthandler.dump_traceback_later(int(os.environ["HANG"]), exit=True)
from flowfake import Clock, QueueMixin
class PClock(Clock):
    # the printer runs every time step, also while nothing on the P3 moves
    def advance(self, t):
        while self.t < t - 1e-9:
            nt = min(t, self.t + self.STEP)
            Clock.advance(self, nt)
            if PRN.on: PRN.step(nt)
            TRACE()
        self.t = max(self.t, t)
clock = PClock(); clock.STEP = 0.05
DBG = os.environ.get('DBG'); SIM_LIMIT = [1e9]; _last = ['']
def TRACE():
    if clock.t > SIM_LIMIT[0]: raise AssertionError('simulated time limit at %.0f s: job %s %s' % (clock.t, job.state, job.message))
    if DBG:
        m = '%s/%s %s' % (job.state, job.step, job.message)
        if m != _last[0]:
            _last[0] = m; print('    %7.1f %s | loop %.1f enc %.1f head %.1f' % (clock.t, m, OUT.loop, enc.get_position(), sp.head))
def _p3_extras():
    # P3_EXTRAS=<dir>, else klippy/extras of a klipper_p3_CM3 checkout next to this repository or in the home folder
    root = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
    for d in (os.environ.get('P3_EXTRAS'), os.path.join(root, '..', 'klipper_p3_CM3', 'klippy', 'extras'),
              os.path.expanduser('~/klipper_p3_CM3/klippy/extras')):
        if d and os.path.exists(os.path.join(d, 'p3_job.py')):
            return d
    raise SystemExit('P3 modules not found: clone https://github.com/XylenC4/klipper_p3_CM3 next to this repository'
                     ' or set P3_EXTRAS=<its klippy/extras>')
EX = _p3_extras()
pkg = types.ModuleType('extras'); pkg.__path__ = [EX]; sys.modules['extras'] = pkg
PI = importlib.import_module('extras.p3_inputs'); PS = importlib.import_module('extras.p3_splice')
PJ = importlib.import_module('extras.p3_job')
class CmdErr(Exception): pass
BLADE, KERF, GEAR, H2, CORE, BUFMAX, ENC, PARK = -20.6, 1.9, 102.5, 66.0, (8.2, 50.4), 850.0, 868.0, 162.7
INF = 1e9
MERGE = -60.0     # the input channels join here (before the blade)
NIN = 3                      # inputs 1-3 loaded
ENC_D = 770.0                # encoder: mm of path after the outgoing gear (the buffer loop lies before it)
P_EN = 1500.0                # encoder -> printer nozzle (tube + extruder)
LOOP_FULL = 121.0            # a free tip: feeding fills the loop up to here first, then the tip moves
MAX_ON, MAX_OFF = 114.0, 113.0
class Out:
    tip_stop = None              # encoder -> extruder gears: a free tip stops there (end-to-end simulation)
    # filament past the outgoing gear: loop (buffer excess, 0 = buffer_min release) and the encoder.
    # cg = string coordinate (mm from the tip) at the gear; the material at the encoder has c_enc =
    # cg - loop - ENC_D. Free tip: feeding fills the loop first once the tip is past the encoder. Grabbed by
    # the printer: c_enc moves with the printer, the outgoing drive changes the loop.
    def reset(s):
        s.loop = 0.; s.max_on = False; s.grabbed = False; s.cg = None; s.c_enc_seen = 0.
        s.errors = []; s.starve = 0.; s.min_loop = 1e9; s.max_loop = 0.
        s.enc_err = 0.; s.noise = 0.; s.slip_every = 0.; s.slip_mm = 0.; s.since_slip = 0.
        s.passed = 0.
    def tip(s):
        st = max(W.strands, key=lambda x: x['head'])
        return st
    def update(s):
        st = s.tip()
        cg = st['head'] - GEAR
        if cg <= 0.:
            s.cg = None; s.loop = 0.; s._switch(); return
        if s.cg is None:
            s.cg = 0.
        d = cg - s.cg
        s.cg = cg
        if s.grabbed:
            s.loop += d
        elif d > 0:
            if s.cg - s.loop - ENC_D >= 3. and s.loop < LOOP_FULL:
                s.loop += min(d, LOOP_FULL - s.loop)
        else:
            s.loop += max(d, -s.loop)
        if not s.grabbed and s.tip_stop is not None and s.cg - s.loop - ENC_D > s.tip_stop:
            s.loop = s.cg - ENC_D - s.tip_stop            # the tip stands at the extruder gears: into the loop
        s._encoder()
        s._switch()
    def c_enc(s):
        return -1e9 if s.cg is None else s.cg - s.loop - ENC_D
    def _encoder(s):
        # material past the wheel (never negative: before the tip arrives nothing turns)
        now = max(0., s.c_enc())
        d = now - s.c_enc_seen
        s.c_enc_seen = now
        if abs(d) < 1e-12:
            return
        m = d * (1. + s.enc_err)
        if s.noise:
            m += random.gauss(0., s.noise) * min(1., abs(d))
        if s.slip_every:
            s.since_slip += abs(d)
            if s.since_slip >= s.slip_every:
                s.since_slip = 0.; m -= s.slip_mm
        s.passed += d
        enc.steps += m * enc.pulses_per_mm
    def _switch(s):
        if s.loop >= MAX_ON: s.max_on = True
        elif s.loop < MAX_OFF: s.max_on = False
        s.min_loop = min(s.min_loop, s.loop) if s.grabbed else s.min_loop
        s.max_loop = max(s.max_loop, s.loop)
        if s.loop > LOOP_FULL + 1. and not any(e.startswith('buffer overfilled') for e in s.errors):
            s.errors.append('buffer overfilled (%.0f, full %.0f)' % (s.loop, LOOP_FULL))
    def pull(s, d):
        # the printer pulls d mm at the nozzle (negative: retraction); an empty loop stalls it (the extruder slips)
        st = s.tip()
        if d > 0 and s.grabbed and st['tail'] > GEAR and s.loop - d < 0.:
            # the string's end has left the outgoing gear: nothing holds it, the printer drags it along
            W.shift(st, d - max(0., s.loop)); s.update()
        if d > 0 and s.loop - d < -2.:
            s.starve += d; return 0.
        s.loop -= d
        s._encoder(); s._switch()
        return d
    def nozzle(s):
        return s.c_enc() - P_EN
OUT = Out()
class Printer:
    # fake printer: loads when the job waits for it, prints the plan at `rate(E)` mm/s (string = A_TRUE x E),
    # JOB_SYNC every 0.5 s, JOB_END at the plan end; records when each joint reaches the nozzle
    on = False
    def setup(s, total, rate, a_true, lead=0., load_speed=20., pause_at=None, sync_every=0.5, path=None):
        s.on = True; s.phase = 'wait'; s.E = 0.; s.total = total; s.rate = rate; s.a = a_true; s.lead = lead
        s.load_speed = load_speed; s.arrivals = []; s.last_sync = -1.; s.sync_every = sync_every
        s.next_mon = 0.; s.pause_at = pause_at; s.stalled = 0.; s.path = path; s.log = []; s.max_rate = 0.
        s.prev = None; s.held = False; s.held_time = 0.; s.holds = 0; s.hook = None; s.pace = True; s.sync = True
        s.retract = None; s.moves = []; s.next_retract = None; s.t_last = None
        s.answer_refs = False; s.hist = []; s.next_hist = 0.; s.refs_answered = 0
    def retractions(s, every, length, speed=35., travel=0.4):
        # every `every` mm of E: retract `length` (E goes back), travel, unretract (E as the live position)
        s.retract = (every, length, speed, travel); s.next_retract = every
    def _refs(s, t):
        # like the printer host: position reports every 0.25 s, JOB_REF with the E interpolated at the reference
        if t >= s.next_hist:
            s.next_hist = t + 0.25; s.hist.append((t, s.E)); s.hist = s.hist[-400:]
        h = s.hist
        for ev in job.events:
            if ev.get('exact') or ev.get('answered') or not h or ev['t'] > h[-1][0] or ev['t'] < h[0][0]:
                continue
            for (t0, e0), (t1, e1) in zip(h[:-1], h[1:]):
                if t0 <= ev['t'] <= t1:
                    ev['answered'] = True; s.refs_answered += 1
                    job.cmd_JOB_REF(G(ID=ev['id'], E=e0 + (e1 - e0) * (ev['t'] - t0) / max(1e-9, t1 - t0)))
                    break
    def may_pull(s, r):
        if not s.pace:
            return True
        # like the host plugin: margin = usable buffer / planned rate - splice time left; hold below 1 s,
        # go on above 5 s
        st = job.get_status(clock.t)
        if st.get('usable_level') is None:
            return True
        m = st['usable_level'] / max(r, 0.1) - st['busy_s']
        if st.get('cut_wait'): m = max(m, 5.1)    # the P3 waits for room before its cut: never hold then
        if s.held and m > 5.: s.held = False
        elif not s.held and m < 1.: s.held = True; s.holds += 1
        if s.held: s.held_time += clock.STEP
        return not s.held
    def joints_c(s):
        st = OUT.tip()
        return sorted(st['head'] - j for j in st['joints'])
    def step(s, t):
        # real elapsed time: the clock steps are shorter than dt while the P3 polls
        dt = t - s.t_last if getattr(s, 't_last', None) is not None else clock.STEP
        s.t_last = t
        if dt <= 0.:
            return
        if t >= s.next_mon:
            s.next_mon = t + 0.5; job._monitor(t)
        if s.answer_refs and s.phase == 'print': s._refs(t)
        if s.hook: s.hook(t)
        if s.phase == 'wait':
            if job.state == 'loading':
                OUT.grabbed = True; s.phase = 'load'; s.log.append(('grab', round(t, 1)))
                job.cmd_JOB_FEED(G(GRIPPED=1))      # like the printer host once the grab is confirmed
        elif s.phase == 'load':
            need = s.lead - OUT.nozzle()
            if need > 1e-6:
                if s.may_pull(s.load_speed):
                    OUT.pull(min(need, s.load_speed * dt))
            else:
                g = G(PATH=s.path) if s.path is not None else G(NOZZLE=s.lead)
                job.cmd_JOB_LOADED(g); s.phase = 'print'; s.t0 = t; s.prev = OUT.nozzle()
                s.log.append(('loaded', round(t, 1), round(OUT.nozzle(), 2)))
        elif s.phase == 'print':
            if s.pause_at and s.pause_at[0] <= s.E < s.pause_at[0] + 1e-9 + s.rate(s.E) * dt:
                pass
            if s.retract and not s.moves and s.E >= s.next_retract and s.E < s.total - 1.:
                ev, ln, sp_, tr = s.retract
                s.next_retract += ev
                s.moves = [[-ln, sp_], [0., tr], [ln, sp_]]
            if s.moves:
                mv = s.moves[0]
                if mv[0] == 0.:
                    mv[1] -= dt
                    if mv[1] <= 1e-9: s.moves.pop(0)
                else:
                    d = math.copysign(min(abs(mv[0]), mv[1] * dt), mv[0])
                    OUT.pull(s.a * d); s.E += d; mv[0] -= d
                    if abs(mv[0]) < 1e-9: s.moves.pop(0)
                if s.sync and t - s.last_sync >= s.sync_every:
                    s.last_sync = t; job.cmd_JOB_SYNC(G(E=s.E))
                return
            r = s.rate(s.E)
            dE = min(r * dt, s.total - s.E) if s.may_pull(r) else 0.
            got = OUT.pull(s.a * dE)
            if dE and got < s.a * dE * 0.5:
                s.stalled += dt
            else:
                s.E += dE
            cn = OUT.nozzle()
            for c in s.joints_c():
                if s.prev < c <= cn:
                    s.arrivals.append((c, s.E))
            s.prev = cn
            if s.sync and t - s.last_sync >= s.sync_every:
                s.last_sync = t; job.cmd_JOB_SYNC(G(E=s.E))
            if s.E >= s.total - 1e-9:
                job.cmd_JOB_SYNC(G(E=s.E)); job.cmd_JOB_END(G()); s.phase = 'ended'
                s.log.append(('end', round(t, 1)))
PRN = Printer()
class ConfigFile:
    def __init__(s): s.vals = {}
    def set(s, sec, k, v): s.vals[(sec, k)] = v
CONFIGFILE = ConfigFile()
class World:
    def reset(s):
        s.strands = [{'tail': -INF, 'head': -PARK, 'spool': i, 'joints': [], 'hot': 0.} for i in range(NIN)]
        OUT.reset()
        s.sel = None; s.log = []; s.errors = []; s.alone = 0.; s.comp_log = 0.; s.heater = 0.; s.heat_on = None; s.heats = []
        heat_mac.variables.update(last_off=clock.t - 1000.0, hist=[])
        s.fans = {}; s.enc = 0.; s.compressed = 0.; s.last_heat = -100.; s.pending = None; s.stop_at = None; s.cuts = 0
    def covers(s, x): return [st for st in s.strands if st['tail'] <= x <= st['head']]
    def spool(s, i): return [st for st in s.strands if st['spool'] == i][0]
    def shift(s, st, d):
        st['tail'] += d; st['head'] += d; st['joints'] = [j + d for j in st['joints']]
    def settle(s):
        # collisions: a head inside another strand
        for a in s.strands:
            for b in s.strands:
                if a is b or a['head'] < MERGE or not (b['tail'] < a['head'] < b['head']) or a['tail'] > b['tail']:
                    continue
                if b['spool'] is None and b['hot'] > 0 and CORE[0] <= b['tail'] <= CORE[1] and clock.t - b['hot'] < 12.:
                    a['joints'] = a['joints'] + [b['tail']] + b['joints']; a['head'] = b['head']
                    s.strands.remove(b); s.log.append(('joint', round(b['tail'], 2), round(clock.t - b['hot'], 2)))
                    return s.settle()
                s.errors.append('collision at %.1f' % a['head'])
W = World()
class Btn:
    def __init__(s, f): s.f = f
    def get_status(s, e=None): return {'state': 'PRESSED' if s.f() else 'RELEASED'}
class EP:
    def __init__(s, f): s.f = f
    def add_stepper(s, st): pass
class MS(QueueMixin):
    commanded_pos = 0.; homing_accel = 0
    def get_steppers(s): return ['ingoing']
    enabled = False
    def do_enable(s, e): W.log.append(('enable', e)); s.enabled = e
    def do_set_position(s, p): s.commanded_pos = p
    def do_move(s, p, v, a, sync=True):          # (homing steps only)
        d = p - s.commanded_pos; s.commanded_pos = p; world({ms: d})
class MSout(MS):
    pass
def world(deltas):
    # one time step of the drives: din = ingoing (selected input's strand), dout = outgoing (strands at its gear)
    din, dout = deltas.get(ms), deltas.get(mo)
    for d, m, name in ((din, ms, 'ingoing'), (dout, mo, 'outgoing')):
        if d is not None and not m.enabled:
            W.errors.append('%s moved while its motor is off' % name); return
    moved = set()
    if din is not None:
        st = W.spool(W.sel)
        at_gear = st['tail'] <= GEAR <= st['head']
        if at_gear and dout is None:
            hot = [j for j in st['joints'] if CORE[0] <= j <= CORE[1]]
            if din > 0 and hot and clock.t - W.last_heat < 12. and W.compressed + din <= 8.:
                W.compressed += din; W.comp_log += din; return        # squeezed in the hot core
            W.alone += din
            if din < 0:                  # stretch before a cut: the gear holds the string, the input tensions
                return
            if abs(W.alone) > 2.5:
                W.errors.append('ingoing alone moved %.1f mm while the outgoing gear holds the filament' % W.alone)
                W.alone = 0.
        if at_gear and dout is not None and abs(din - dout) > 1e-9:
            hot = [j for j in st['joints'] if CORE[0] <= j <= CORE[1]]
            if hot and clock.t - W.last_heat < 12. and abs(din - dout) <= 0.04 * abs(din) + 1e-6:
                # both drives on a string with a hot joint in the core: the part past the joint moves with the
                # outgoing drive, the part before it with the ingoing one, the joint takes the difference
                j0 = max(hot)
                st['tail'] += din; st['head'] += dout
                st['joints'] = [j + (dout if j >= j0 else din) for j in st['joints']]
                W.comp_log += din - dout
                moved.add(id(st)); W.settle(); OUT.update(); return
            if abs(din - dout) > 0.04 * abs(din) + 1e-6:
                W.errors.append('drives disagree %.4f / %.4f' % (din, dout))
        W.shift(st, din); moved.add(id(st))
    if dout is not None:
        for st in list(W.strands):
            if id(st) in moved or not (st['tail'] <= GEAR <= st['head']):
                continue
            if st['spool'] is not None:
                W.errors.append('outgoing alone pulls input %d (%.2f mm)' % (st['spool'] + 1, dout))
            W.shift(st, dout)
    W.settle()
    OUT.update()
clock.hook = world
ms, mo = MS().bind_clock(clock), MSout().bind_clock(clock)
def home1(): return bool(W.covers(0.))
class Homing:
    def manual_home(s, th, eps, pos, speed, probe, triggered, check):
        ep = eps[0][0]; target = pos[0]; d = 1 if target > ms.commanded_pos else -1
        while (target - ms.commanded_pos) * d > 0:
            ms.do_move(ms.commanded_pos + d * 0.05, speed, 0)
            if ep.f() == triggered: return [ms.commanded_pos, 0, 0, 0]
        if check: raise CmdErr("No trigger on %s after full movement" % eps[0][1])
class Cam:
    homed = False
    def get_status(s, e): return {'homed': s.homed}
cam = Cam()
class Cutter:
    homed = False
    def home(s, power=None, what='', force=False):
        if not force and (home1() or W.covers(H2)): raise CmdErr("%s: filament at home_1" % what)
        s.homed = True; W.log.append(('cutter_home', force)); return 0., 0.
    def cut(s, power=None, what=''):
        assert s.homed
        W.cuts += 1; clock.advance(clock.t + 2.5)
        for st in W.covers(BLADE):
            right = {'tail': BLADE + KERF / 2, 'head': st['head'], 'spool': None,
                     'joints': [j for j in st['joints'] if j > BLADE], 'hot': 0.}
            st['head'] = BLADE - KERF / 2; st['joints'] = [j for j in st['joints'] if j < BLADE]
            W.strands.append(right)
        W.log.append(('cut',))
cutter = Cutter()
class Macro:
    def __init__(s, v): s.variables = v
W.reset = W.reset
heat_mac = Macro({'max_power': 0.75, 'max_time': 8.0, 'min_off': 10.0, 'budget': 25.0, 'window': 120.0,
                  'last_off': -1000.0, 'hist': []})
geo_mac = Macro({'cutter_blade': BLADE})
W.reset()
class Gcode:
    def register_command(s, *a, **k): pass
    def run_script_from_command(s, c):
        W.log.append(('gcode', c))
        if c.startswith('CAM_HOME') and inp.lock and not inp.busy:
            raise CmdErr("CAM_HOME: " + inp.lock)
        if c == 'CAM_HOME':
            if home1() or W.covers(H2): raise CmdErr("CAM_HOME: filament at home_1")
            cam.homed = True; cutter.homed = True
        elif c == 'CAM_HOME CUTTER=0':
            cam.homed = True                            # the cam alone: no path check, the cutter stays
        elif c.startswith('CAM_SELECT'):
            # (p3_cam._job_check: while a job holds the path only its own calls, an input busy, move the cam)
            if inp.lock and not inp.busy: raise CmdErr("CAM_SELECT: " + inp.lock)
            W.sel = int(c.split('=')[1]) - 1
        elif c.startswith('INPUT_HOME'): inp.cmd_INPUT_HOME(G(INPUT=int(c.split('=')[1])))
        elif c.startswith('SET_PIN'):
            parts = dict(x.split('=') for x in c.split()[1:]); pin, v = parts['PIN'], float(parts['VALUE'])
            if pin == '_splice_heater':
                if v > 0 and W.heat_on is None:
                    W.heat_on = clock.t
                    for st in W.strands:
                        if st['spool'] is None and CORE[0] <= st['tail'] <= CORE[1]: st['hot'] = clock.t
                elif v == 0 and W.heat_on is not None:
                    W.last_heat = clock.t; W.compressed = 0.
                    W.heats.append(round(clock.t - W.heat_on, 2)); W.heat_on = None
                W.heater = v
            else: W.fans[pin] = v
        else: raise AssertionError(c)
gcode = Gcode()
home_ep = EP(home1)
rod_eps = [EP(lambda i=i: i < NIN) for i in range(8)]
pins = ['PA4', 'PA5', 'PA6', 'PA7', 'PC4', 'PC5', 'PB13', 'PB9']
pin_eps = {'PE15': home_ep, **{p: rod_eps[i] for i, p in enumerate(pins)}}
class Enc:
    pulses_per_mm = 52.2; steps = 0.; offset_steps = 0.
    def get_position(s): return (s.steps - s.offset_steps) / s.pulses_per_mm
enc = Enc()
class Reactor:
    NOW = 0
    callbacks = []
    def register_callback(s, f): s.callbacks.append(f)
    def register_timer(s, f): return f
    def update_timer(s, *a): pass
    def monotonic(s): return clock.t
    def pause(s, t):
        clock.advance(t)
        if W.stop_at and W.stop_at[0](): W.stop_at = None; trigger_touch(*STOP_XY)
reactor = Reactor()
class Toolhead:
    def wait_moves(s): clock.wait_moves(); W.alone = 0.
    def get_status(s, e): return {'estimated_print_time': clock.t}
class P:
    command_error = CmdErr
    def __init__(s): s.h = {}
    def get_reactor(s): return reactor
    def lookup_object(s, n, default=None):
        return {'pins': types.SimpleNamespace(setup_pin=lambda t, p: pin_eps[p]), 'gcode': gcode,
                'manual_stepper ingoing': ms, 'manual_stepper outgoing': mo, 'homing': Homing(), 'p3_cam': cam,
                'toolhead': Toolhead(), 'mcu': clock, 'p3_cutter': cutter, 'filament_encoder p3': enc,
                'gcode_macro SPLICE_HEAT': heat_mac, 'gcode_macro _SPLICE_GEOMETRY': geo_mac,
                'gcode_button home_1': Btn(home1), 'gcode_button home_2': Btn(lambda: bool(W.covers(H2))),
                'gcode_button buffer_max': Btn(lambda: OUT.max_on),
                'gcode_button buffer_min': Btn(lambda: OUT.loop <= 0.),
                'p3_splice': globals().get('sp'), 'p3_job': globals().get('job'),
                'p3_inputs': globals().get('inp'), 'p3_usage': USAGE, 'configfile': CONFIGFILE,
                **{'gcode_button rod_%d' % (i + 1): Btn(lambda i=i: i < NIN) for i in range(8)}}.get(n, default)
    def register_event_handler(s, e, f): s.h.setdefault(e, []).append(f)
pr = P()
class Cfg:
    v = {'stepper': 'ingoing', 'home_pin': 'PE15', 'home_button': 'home_1', 'outgoing_stepper': 'outgoing',
         'encoder': 'p3', 'buffer_max_button': 'buffer_max', 'buffer_min_button': 'buffer_min',
         'home_2_button': 'home_2', 'geometry_macro': '_SPLICE_GEOMETRY'}
    def get_printer(s): return pr
    def get_name(s): return 'p3_inputs'
    def get(s, k, d=None): return s.v.get(k, d)
    def getlist(s, k, d=None):
        return {'rod_pins': pins, 'rod_buttons': ['rod_%d' % i for i in range(1, 9)]}.get(k, d)
    def getfloat(s, k, d=None, **kw): return d
    def getchoice(s, k, choices, d=None): return choices[d]
    def getint(s, k, d=None, **kw): return d
    def getintlist(s, k, d=None, **kw): return d
    def get_prefix_options(s, p): return [k for k in s.v if k.startswith(p)]
    def getfloatlist(s, k, d=None, count=None):
        if k == 'park_length': return [PARK] * 8
        if k in s.v: return [float(x) for x in s.v[k].split(',')]
        return d
    error = Exception
class JobCfg(Cfg):
    v = dict(Cfg.v, pair_pla_petg='1, 4, 2')
    # P3_CFG=k=v,...: [p3_job] options (sim_file.py), else the module's defaults
    o = dict(kv.split('=', 1) for kv in os.environ.get('P3_CFG', '').split(',') if '=' in kv)
    def get_name(s): return 'p3_job'
    def getfloat(s, k, d=None, **kw): return float(s.o[k]) if k in s.o else d
    def getint(s, k, d=None, **kw): return int(s.o[k]) if k in s.o else d
    def getboolean(s, k, d=None): return s.o[k] not in ('0', 'False', 'false') if k in s.o else d
class Usage:
    # counting fake of p3_usage: what p3_inputs / p3_splice report
    def __init__(s): s.mm = 0.; s.splices = 0; s.journals = 0; s.consolidations = 0; s.session = False
    def add_length(s, mm): s.mm += mm
    def add_splice(s, n=1): s.splices += n
    def end_of_procedure(s):
        if s.session: s.journals += 1
        else: s.consolidations += 1
    def session_begin(s): s.session = True
    def session_end(s): s.session = False; s.end_of_procedure()
USAGE = Usage()
inp = PI.P3Inputs(Cfg()); sp = PS.P3Splice(Cfg()); job = PJ.P3Job(JobCfg())
inp.path_cal_id = 'sim'            # path calibration done
for e in ('klippy:mcu_identify', 'klippy:connect'):
    for f in pr.h.get(e, []): f()
STOP_XY = (650, 330)
def trigger_touch(x, y):
    for f in pr.h['p3_touch:event']: f({'type': 'press', 'x': x, 'y': y})
class G:
    def __init__(s, **kw): s.kw = kw; s.out = []
    def get_int(s, k, d=None, minval=None, maxval=None):
        v = s.kw.get(k, d)
        if v is None or (minval is not None and v < minval) or (maxval is not None and v > maxval): raise CmdErr('%s range' % k)
        return int(v)
    def get(s, k, d=None):
        raw = s.kw.get('__raw__') or {}
        if k in raw: return raw[k]
        v = s.kw.get(k, d)
        if v is None: raise CmdErr('missing %s' % k)
        return str(v)
    def get_float(s, k, d=None, minval=None, maxval=None, above=None):
        v = s.kw.get(k, d)
        if v is None: return None
        if (minval is not None and v < minval) or (maxval is not None and v > maxval): raise CmdErr('%s range' % k)
        return v
    def respond_info(s, m): s.out.append(m); print('   ', m)
    def error(s, m): return CmdErr(m)



# buffer loop when each cut starts (the printer draws from it through the splice)
CUT_LOOPS = []
_splice_next = job._splice_next
def _rec_cut(nj):
    if OUT.grabbed: CUT_LOOPS.append(round(OUT.loop, 1))
    return _splice_next(nj)
job._splice_next = _rec_cut
def fresh(scale=1.0):
    CUT_LOOPS[:] = []
    if scale is not None:
        job.scale_default, job.scale_sigma_default = scale, 0.02
    W.reset(); cam.homed = cutter.homed = False
    for i in range(8): inp.inputs[i]['homed'] = False
    sp.session = None; inp.lock = ''; inp.busy = 0; inp.stop_request = False
    sp.head, sp.joints = 0., []
    job._reset_job(); job.segments, job.plan_complete = [], False
    enc.steps = enc.offset_steps = 0.
    PRN.on = False; reactor.callbacks[:] = []
SNAP = os.environ.get('SNAP')
def snap(name):
    if SNAP:
        import json
        st = {'p3_job': job.get_status(clock.t), 'p3_inputs': inp.get_status(clock.t),
              'webhooks': {'state': 'ready'}, 'p3_cam': {'homed': True, 'drive': (job.cur or 0) + 1}}
        json.dump(st, open(os.path.join(SNAP, name + '.json'), 'w'), default=str)
def run_task():
    # the job's background task (registered with register_callback) runs to its end
    while reactor.callbacks:
        reactor.callbacks.pop(0)(clock.t)
def release_and_trim():
    # the printer releases the filament at the end: what it consumed is gone
    OUT.grabbed = False
    st = OUT.tip(); cn = OUT.nozzle()
    if cn > 0:
        st['head'] -= cn; st['joints'] = [j for j in st['joints'] if j < st['head']]
        OUT.cg -= cn; OUT.c_enc_seen = max(0., OUT.c_enc_seen - cn)
def plan_targets(segs):
    J, out = 0., []
    for s in segs[:-1]:
        J += s[1]; out.append(J)
    return out
def start(segs, mats='1:PLA,2:PETG,3:PLA', last=1, **kw):
    g = G(SEGMENTS=','.join('%d:%g' % s for s in segs), LAST=last); job.cmd_JOB_ADD_SEGMENTS(g)
    kw.setdefault('END_OUT', 0)      # the old end (JOB_END -> ended -> JOB_UNLOAD) unless a test sets it
    g = G(MATERIALS=mats, **kw); job.cmd_JOB_START(g)
    return g
def report(name, segs):
    J = plan_targets(segs)
    errs = []
    for k, (c, E) in enumerate(PRN.arrivals):
        errs.append(E - J[k])
    print("  %s: joints at the nozzle (E error mm): %s" % (name, ' '.join('%+.1f' % e for e in errs)))
    st = job.get_status(clock.t)
    print("    scale %.5f fit %s, splices %d %s s, buffer loop min %.1f max %.1f, starved %.0f mm, stalled %.1f s,"
          " printer held %d x %.0f s" % (st['scale'], st['fit'], st['splices'], st['splice_times'], OUT.min_loop,
                                        OUT.max_loop, OUT.starve, PRN.stalled, PRN.holds, PRN.held_time))
    print("    buffer %s: %d references, loop at the cuts min %s" % (
        job.cal_sensor, len([x for x in job.events if x['used']]), min(CUT_LOOPS) if CUT_LOOPS else '-'))
    return errs, st

random.seed(int(os.environ.get("SIM_SEED", "1")))
