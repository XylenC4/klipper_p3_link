# usage: python3 -P tests/test_clear_path.py
# JOB_CLEAR_PATH for an input that ran out (its switch free, the rest in the path up to home_2; P3 2026-12-24):
#   refused without FORCE=1 (the screen asks "Really sure? Can cause collision" first);
#   held: FORCE=1 pulls it back until home_1 is free and drives the rest out of the input, the job ends idle;
#   loose (the ingoing gear does not hold it any more): nothing moves, a clear error, the user takes it out.
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'sim'))

def world():
    src = open(os.path.join(HERE, '..', 'sim', 'sim_e2e.py')).read()
    g = {'__name__': 'sim_e2e_lib', '__file__': os.path.join(HERE, '..', 'sim', 'sim_e2e.py')}
    exec(compile(src.split('# ---- scenarios')[0], 'sim_e2e.py', 'exec'), g)
    return g

def run(held):
    g = world()
    P, W = g['P'], g['P'].W
    job, inp, clock = P.job, P.inp, P.clock
    ROD = -P.PARK - 40.
    def present(i):
        return any(s['spool'] == i and s['tail'] <= ROD <= s['head'] for s in W.strands)
    inp.btn_rods = [P.Btn(lambda i=i: present(i)) for i in range(8)]
    inp.rod_endstops = [P.EP(lambda i=i: present(i)) for i in range(8)]
    k = 2
    W.strands = [s for s in W.strands if s['spool'] != k]
    if held:
        W.strands.append({'tail': ROD + 20., 'head': 80., 'spool': k, 'joints': [], 'hot': 0.})
    else:
        W.strands.append({'tail': -P.INF, 'head': ROD - 60., 'spool': k, 'joints': [], 'hot': 0.})
        W.strands.append({'tail': ROD + 150., 'head': 80., 'spool': None, 'joints': [], 'hot': 0.})
    assert not present(k) and inp._home_triggered()
    try:
        job.cmd_JOB_CLEAR_PATH(P.G(INPUT=k + 1, CUT=0))
        raise AssertionError('not refused without FORCE')
    except Exception as e:
        assert 'FORCE=1' in str(e), e
    job.cmd_JOB_CLEAR_PATH(P.G(INPUT=k + 1, CUT=0, FORCE=1))
    while P.reactor.callbacks:
        P.reactor.callbacks.pop(0)(clock.t)     # the job's task (runs in simulated time)
    print('  %s: job %s, %r / %r, errors %s' % ('held' if held else 'loose', job.state, job.message, job.error,
                                              W.errors[:2]))
    if held:
        assert job.state == 'idle' and 'out of the input' in job.message, (job.state, job.message, job.error)
        assert not inp._home_triggered() and not present(k)
        s = [s for s in W.strands if s['spool'] == k][0]
        assert s['head'] < ROD, s
    else:
        assert job.state == 'error' and 'by hand' in job.error, (job.state, job.error)
    assert not W.errors, W.errors

for held in (True, False):
    run(held)
print('ok')
