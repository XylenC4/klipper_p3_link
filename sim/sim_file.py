# Plays a slicer's G-code file through the end-to-end simulation (printer + this host's core + the simulated
# P3 with its real job module) and reports what matters: joints at the nozzle against the tool changes, speed
# factor, pauses, starving, buffer references, M220 lines of the file while the P3 limits the speed.
# usage (from the top folder): python3 -P sim/sim_file.py <file.gcode> [options]
#   --splice-offset MM    joint after the tool change (the host's splice_offset), default 0
#   --tool-map 0:1,1:2    tool -> input (default T<n> -> input n+1)
#   --scale A             the printer's true string mm per E mm (default 1.01)
# A first start calibration runs first (SPLICER_CALIBRATE with a careful simulated user).
#   --hidden MM           purge in the start macro that the file does not show
#   --no-noise            encoder without noise / slips
# The file gets SPLICER_PRINT_START after its first M109 (heat wait) and SPLICER_PRINT_END after its last extrusion unless
# it has them. LAT=<min,max> sets the link delay (sim_e2e.py).
# DRIFT=<file>: the printer's true string mm per E changes along the print, lines '<E mm> <factor>' (linear in
# between, the last factor after the end; measured on the hardware: +0.5 % over 20 m). CHUNK_MAX=<n>: segments
# per JOB_ADD_SEGMENTS (the host's chunk_max). ENC_ERR=<start>,<end>: the encoder's own error (fraction, + counts
# more) goes linearly from start to end over the print (an encoder that drifts against the drives). P3_CFG=k=v,...:
# [p3_job] options of the simulated P3 (e.g. encoder_track=0, calibration_force_interval=0 for the old behaviour).
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import os, sys, re, argparse, time as _time
HERE = os.path.dirname(os.path.abspath(__file__))
ap = argparse.ArgumentParser()
ap.add_argument('gcode')
ap.add_argument('--splice-offset', type=float, default=0.)
ap.add_argument('--tool-map', default='')
ap.add_argument('--scale', type=float, default=1.01)
ap.add_argument('--hidden', type=float, default=0.)
ap.add_argument('--no-noise', action='store_true')
args = ap.parse_args()
src = open(os.path.join(HERE, 'sim_e2e.py')).read()
lib = src.split('# ---- scenarios')[0]
g = {'__name__': 'sim_e2e_lib', '__file__': os.path.join(HERE, 'sim_e2e.py')}
exec(compile(lib, 'sim_e2e.py', 'exec'), g)
P = g['P']; OUT = g['OUT']; job = g['job']; clock = g['clock']

lines = open(args.gcode, errors='replace').read().splitlines()
up = [l.split(';', 1)[0].strip().upper() for l in lines]
if not any(u.startswith('SPLICER_PRINT_START') for u in up):
    k = next((i for i, u in enumerate(up) if u.startswith('M109')), 0)
    lines.insert(k + 1, 'SPLICER_PRINT_START'); up.insert(k + 1, 'SPLICER_PRINT_START')
if not any(u.startswith('SPLICER_PRINT_END') for u in up):
    k = max(i for i, u in enumerate(up) if re.match(r'^G[0-3]\b.*E', u))
    lines.insert(k + 1, 'SPLICER_PRINT_END')
tools = sorted(set(int(u[1:]) for u in up if re.match(r'^T\d+$', u)))
est = next((l.split('=', 1)[1].strip() for l in lines if 'estimated printing time (normal mode)' in l), '?')
P.NIN = max(4, len(tools))
cfg = {'splice_offset': args.splice_offset, 'tool_map': args.tool_map}
if os.environ.get('CHUNK_MAX'): cfg['chunk_max'] = int(os.environ['CHUNK_MAX'])
# first start calibration by a careful user (2 mm feed steps near the colour change, confirms at once)
store = {}
g['calibrate'](store, a_true=args.scale, step=2., late=0.)
assert g['HOST'].core.state == 'done', (g['HOST'].core.state, g['HOST'].core.error)
print("calibration: encoder -> nozzle %.1f (true %.1f, the encoder starts counting a few mm after the tip), scale %s"
      % (store['path'], P.P_EN, store.get('scale')))
drv = g['setup'](lines, a_true=args.scale, store=store, cfg=cfg, hidden=args.hidden, scale=None)
PR = g['PR']; HOST = g['HOST']
# DRIFT=<file of 'E rel'>: the printer's true string mm per E changes along the print (measured on the hardware)
import bisect as _bis
if os.environ.get('DRIFT'):
    _d = [tuple(map(float, l.split())) for l in open(os.environ['DRIFT']) if l.strip() and not l.lstrip().startswith('#')]
    _de = [x[0] for x in _d]; _a0 = PR.a
    def _rel(e):
        i = _bis.bisect_left(_de, e)
        if i <= 0: return _d[0][1]
        if i >= len(_d): return _d[-1][1]
        (e0, r0), (e1, r1) = _d[i - 1], _d[i]
        return r0 + (r1 - r0) * (e - e0) / (e1 - e0)
    _ext = PR._extrude
    def _extrude_drift(de):
        PR.a = _a0 * _rel(PR.live_e); _ext(de)
    PR._extrude = _extrude_drift
if not args.no_noise:
    OUT.noise, OUT.slip_every, OUT.slip_mm = 0.05, 300., 0.5
if os.environ.get('ENC_ERR'):
    _e0, _e1 = map(float, os.environ['ENC_ERR'].split(','))
    _ext2 = PR._extrude
    def _extrude_encerr(de):
        OUT.enc_err = _e0 + (_e1 - _e0) * min(1., max(0., PR.live_e / max(1., (HOST.core.plan or {}).get('total', 1.)))); _ext2(de)
    PR._extrude = _extrude_encerr
# M220 from the file while the host limits the speed
m220 = {'n': 0, 'while_limited': 0, 'restored_after': []}
real_exec = PR._exec
def exec_(line, from_file):
    u = line.split(';', 1)[0].strip().upper()
    if from_file and u.startswith('M220'):
        m220['n'] += 1
        if PR.factor < 0.99:
            m220['while_limited'] += 1
            m220['pending'] = (clock.t, PR.factor)
    real_exec(line, from_file)
PR._exec = exec_
speed_hist = {}
phase = {}
def watch(t):
    st = HOST.core.state
    if st == 'printing':
        phase.setdefault('print', t)
    elif 'print' in phase and 'end' not in phase:
        phase['end'] = t
    if st != 'printing':
        return
    k = round(PR.factor, 1) if not PR.paused else 'paused'
    speed_hist[k] = speed_hist.get(k, 0.) + 0.25
    # the host's factor on the printer again (it may have changed its own value in between)
    p = m220.get('pending')
    sf = HOST.core.sent_factor
    if p and sf is not None and abs(PR.factor - sf) < 0.02:
        m220['restored_after'].append(round(t - p[0], 1)); m220.pop('pending')
drv.user = watch
P.SIM_LIMIT[0] = clock.t + 100000.
t0 = _time.time()
g['run_until'](lambda: HOST.core.state in ('done', 'error', 'cancelled'), 100000)
c = HOST.core
errs = g['arrival_errors']()
print("file %s: %d tools, %d segments, %.0f mm, slicer estimate %s" % (os.path.basename(args.gcode), len(tools),
      len(c.plan['segments']), c.plan['total'], est))
for w in c.warnings:
    print("  plan warning:", w)
def _pure_time(lines):
    # the file's moves at their feed rates (no acceleration): the printer's time without the P3
    pos, feed, t = [0., 0., 0.], 1500., 0.
    for raw in lines:
        l = raw.split(';', 1)[0].strip()
        if not l or l.split()[0].upper() not in ('G0', 'G1'):
            continue
        w = dict((a.upper(), float(b)) for a, b in g['_WORD'].findall(l[2:]))
        feed = w.get('F', feed)
        new = [w.get(a, pos[i]) for i, a in enumerate('XYZ')]
        d = sum((new[i] - pos[i]) ** 2 for i in range(3)) ** 0.5
        pos = new
        t += d / (feed / 60.) if d > 1e-9 else abs(w.get('E', 0.)) / (feed / 60.)
    return t
pt = phase.get('end', clock.t) - phase.get('print', 0.)
print("  core %s %s, P3 %s %s; printing (loaded -> end) %.0f s, the file's moves alone %.0f s; %.0f s real" % (
    c.state, c.error, job.state, job.error, pt, _pure_time(lines), _time.time() - t0))
print("  joints at the nozzle (mm): %s" % (' '.join('%+.1f' % e for e in errs),))
print("  printer paused %d x (%.0f s incl. loading), lowest speed factor %.0f %%, starved %.1f mm, shift %+.1f, scale %.4f" % (
    PR.pauses, PR.pause_time, 100 * PR.min_factor, PR.starved, c.shift, job.scale))
print("  file M220: %d lines, %d while the host limited the speed (host's factor back after %s s)" % (
    m220['n'], m220['while_limited'], m220['restored_after'][:10]))
print("  printing time per speed factor (s): %s" % (', '.join('%s: %.0f' % (k if k == 'paused' else '%d %%' % (100 * k), v)
                                              for k, v in sorted(speed_hist.items(), key=lambda kv: str(kv[0]))),))
print("  " + g['ref_summary'](c.e0))
_ev = job.events
print("  refused by the P3: %d commands %s" % (len(HOST.p3_errors), [x[1][:60] for x in HOST.p3_errors[:2]]))
print("  encoder scale %.5f (from %d reference pairs), buffer calibrations %d (%d forced)" % (
      job.enc_k, job.enc_k_n, job.cal_count, job.cal_force_count))
print("  scale fit: final %.5f (fit n=%s), references used %d / %d, outliers %d (first at E %s)" % (job.scale,
      (job.fit or {}).get('n'), sum(1 for x in _ev if x.get('used')), len(_ev), sum(1 for x in _ev if x.get('outlier')),
      next((round(x['e']) for x in _ev if x.get('outlier')), None)))
if errs:
    q = len(errs) // 4 or 1
    print("  joints by quarter of the print: " + ', '.join('mean %+.1f (min %+.1f max %+.1f)' % (
          sum(errs[i:i+q]) / len(errs[i:i+q]), min(errs[i:i+q]), max(errs[i:i+q])) for i in range(0, len(errs), q)))
print("  min buffer loop at the cuts: %.0f mm; P3 errors %s %s" % (min(P.CUT_LOOPS) if P.CUT_LOOPS else -1, P.W.errors, OUT.errors))
ok = (c.state == 'done' and job.state == 'idle' and PR.starved == 0. and not P.W.errors and not OUT.errors
      and len(errs) == len(c.plan['segments']) - 1 and all(abs(e) < 5. for e in errs))
print("sim file OK" if ok else "sim file: PROBLEMS")
sys.exit(0 if ok else 1)
