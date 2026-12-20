# Loading: old filament still in the tube blocks the tip. The P3 pushes slowly over the last load_check_length mm
# before the extruder, sees that the encoder does not count what the drives push, takes the excess back out of the
# buffer and waits until the user cleared the path (JOB_LOAD_CONTINUE). usage: python3 -P tests/test_load_blocked.py
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(HERE, '..', 'sim')
g = {'__name__': 'sim_e2e_lib', '__file__': os.path.join(SIM, 'sim_e2e.py')}
exec(compile(open(os.path.join(SIM, 'sim_e2e.py')).read().split('# ---- scenarios')[0], 'sim_e2e.py', 'exec'), g)
P, OUT, job, W = (g[k] for k in ('P', 'OUT', 'job', 'W'))
GEAR, HOTEND, SCALE = 632.8, 147.6, 0.9191
g['P_GEAR'] = GEAR; P.P_EN = GEAR + HOTEND

def run(block_at):
    # old filament: the free tip stops block_at mm past the encoder (None: path clear)
    lines = ['G28', 'M83', 'T0', 'SPLICER_PRINT_START']
    for k, l in enumerate([900., 300., 400.]):
        if k:
            lines.append('T%d' % (k % 2,))
        x = 0.
        while l > 1e-6:
            e = min(5., l); l -= e; x = 60. - x
            lines.append('G1 X%.0f E%.4f F1200' % (x, e))
    lines.append('SPLICER_PRINT_END')
    store = {'to_extruder': GEAR, 'path': GEAR + HOTEND, 'scale': SCALE}
    drv = g['setup'](lines, a_true=SCALE, store=store, scale=SCALE)
    core = g['HOST'].core
    st = job.get_status(g['clock'].t)
    store['path_cal_id'] = st.get('path_cal_id')
    core.on_p3_status(st, g['clock'].t + g['HOFF'])
    clear = OUT.tip_stop
    if block_at is not None:
        OUT.tip_stop = block_at
    seen = {'asked': 0, 'loop': 0., 'tip': None, 'speeds': []}
    feed = job._feed
    def feed_(dist, speed, cond=None):
        if not job.loaded and job.step == 'push':
            seen['speeds'].append((round(OUT.c_enc()), speed))
        return feed(dist, speed, cond)
    job._feed = feed_
    def user(t):
        if not OUT.grabbed:
            seen['loop'] = max(seen['loop'], OUT.loop)
        if job.load_blocked is not None and job.step == 'blocked':
            st = job.get_status(t)
            assert st['load_blocked'] and st['state'] in ('preparing', 'loading'), st
            seen['asked'] += 1; seen['tip'] = OUT.c_enc(); seen['loop_wait'] = OUT.loop
            OUT.tip_stop = clear                      # the user pulled the old filament out
            job.cmd_JOB_LOAD_CONTINUE(g['G']())
    drv.user = user
    try:
        g['run_until'](lambda: core.state in ('done', 'error', 'cancelled'), 20000)
    finally:
        job._feed = feed; OUT.tip_stop = clear
    return core, seen, g['arrival_errors']()

if __name__ == '__main__':
    for block in (None, 300., GEAR - 60.):
        core, seen, errs = run(block)
        print('  old filament at %s: asked %d x (tip at %s, loop then %s), loop before the grab at most %.0f, joints %s'
              % ('-' if block is None else '%.0f' % block, seen['asked'], seen['tip'] and round(seen['tip']),
                 seen.get('loop_wait') and round(seen['loop_wait']), seen['loop'], ' '.join('%+.1f' % e for e in errs)))
        assert core.state == 'done' and job.state == 'idle' and not W.errors and not OUT.errors, \
            (core.state, core.error, job.error, W.errors, OUT.errors)
        assert seen['asked'] == (0 if block is None else 1), seen
        if block is not None:
            # the excess went back out of the buffer; at full feed speed at most ~40 mm above full (250 mm fit)
            assert abs(seen['tip'] - block) < 2. and seen['loop_wait'] <= 121.5 and seen['loop'] < 121. + 45., seen
            if block > GEAR - 10. - job.load_check_length:
                assert seen['loop'] < 121. + 20., seen          # in the slow stretch: little
        assert all(abs(e) < 3. for e in errs) and g['PR'].starved == 0., errs
        slow = [v for at, v in seen['speeds'] if at >= GEAR - 10. - job.load_check_length - 1.]
        assert slow and max(slow) <= job.load_check_speed, seen['speeds']
    print('loading with old filament in the path OK')
