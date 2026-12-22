# usage: python3 tests/test_splice_offset.py
# The splice offset set on the P3 (Menu > Splice offset, p3_job JOB_SPLICE_OFFSET) is used from the next plan on:
# the host plans with the P3's 'next' value (else its own splice_offset), sends it in JOB_START, a resumed job keeps
# the offset it was planned with, and the file check's cached plan is made again when the offset changes.
import os, sys, tempfile
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'moonraker', 'components', 'p3_link'))
sys.path.insert(0, os.path.join(HERE, '..', 'sim'))
from core import Core
from gcodegen import generate

lines, truth = generate([[0], [0, 1], [1, 2], [2]], layers=8)
path = os.path.join(tempfile.mkdtemp(), 'f.gcode')
open(path, 'w').write('\n'.join(['SPLICER_PRINT_START'] + lines + ['SPLICER_PRINT_END']) + '\n')
def joints(plan):
    J, js = 0., []
    for s in plan['segments'][:-1]:
        J += s[1]; js.append(J)
    return js
c = Core(cfg={'splice_offset': 3.7})
c.p3 = {'splice_offset': {'next': None, 'job': None, 'default': 3.7}}
assert c.splice_offset() == 3.7
p0 = c.prepare(path)
assert p0['offset'] == 3.7, p0['offset']
c.p3 = {'splice_offset': {'next': 5.0, 'job': None, 'default': 3.7}}
assert c.splice_offset() == 5.0
p1 = c.prepare(path)
assert p1 is not p0 and p1['offset'] == 5.0                 # not the cached plan of the old offset
d = [b - a for a, b in zip(joints(p0['plan']), joints(p1['plan']))]
assert d and all(abs(x - 1.3) < 1e-6 for x in d), d          # every joint 1.3 mm later
assert c.prepare(path) is p1                                 # same offset: cached
# JOB_START carries the offset the job is planned with
p1['plan']['splice_offset'] = 5.0
assert c._start_line(p1['plan'], path).startswith('JOB_START SPLICE_OFFSET=5.0'), c._start_line(p1['plan'], path)
# a resumed job plans with the job's offset, not with the one changed since for the next print
c.p3 = {'splice_offset': {'next': 9.0, 'job': 5.0, 'default': 3.7}}
c.start_sig = (c._start_line(p1['plan'], path), [list(x) for x in p1['plan']['segments']])
c.gone, c.state = True, 'prepare'
c._close_gone_prompt = lambda: None
c._send_tower = lambda prep: None
c._resume_job(path, 0.)                                      # raises if the plan differs
assert not c.gone
print("splice offset test OK")
