# usage: python3 tests/test_planner.py
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'moonraker', 'components', 'p3_link'))
sys.path.insert(0, os.path.join(HERE, '..', 'sim'))
from planner import Planner, PlanError, preflight, parse_tool_map, verify as _verify
def verify(lines, *a, **k):
    # the cases below are about the start: each file ends with SPLICER_PRINT_END (its absence is tested on its own)
    return _verify(list(lines) + ['SPLICER_PRINT_END'], *a, **k)
from gcodegen import generate

def check(lines, truth, fw=False, **kw):
    p = Planner(**kw).plan(lines)
    J, js = 0., []
    for s in p['segments'][:-1]:
        J += s[1]; js.append(J)
    # (the generator retracts 0.8 mm before each change: the joint is at the furthest E, before that retract)
    want = [e + (0. if fw else 0.8) + kw.get('splice_offset', 0.) for e, t in truth['changes']]
    assert len(js) == len(want), (js, want)
    assert all(abs(a - b) < 1e-3 for a, b in zip(js, want)), (js, want)
    assert abs(p['total'] - truth['total']) < 1e-3, (p['total'], truth['total'])
    return p

seqs = [[0], [0, 1], [1, 2], [2], [2, 0], [0]]
for absolute in (False, True):
    for fw in (False, True):
        lines, truth = generate(seqs, layers=30, absolute=absolute, fw_retract=fw)
        p = check(lines, truth, fw=fw)
        print("  %s%s: %d segments, %.0f mm, inputs %s, materials %s" % (
            'M82' if absolute else 'M83', ' + G10/G11' if fw else '', len(p['segments']), p['total'],
            [s[0] for s in p['segments']][:8], p['materials']))
# splice offset, tool map, merge (T1 and T2 on the same input)
lines, truth = generate(seqs, layers=12)
p = check(lines, truth, splice_offset=-10.)
p2 = Planner(tool_map=parse_tool_map('0:4, 1:2, 2:2')).plan(lines)
assert all(s[0] in (4, 2) for s in p2['segments'])
assert all(a[0] != b[0] for a, b in zip(p2['segments'], p2['segments'][1:]))   # merged
assert abs(sum(s[1] for s in p2['segments']) - truth['total']) < 1e-3
assert p['materials'] == {1: 'PLA', 2: 'PETG', 3: 'PLA', 4: 'PLA'}, p['materials']
# no marker: counts from the start of the file (including the extrusion before it)
lines, truth = generate(seqs, layers=6, marker=False)
p = Planner().plan(lines)
assert not p['marker'] and abs(p['total'] - truth['total'] - 15.) < 1e-3, (p['total'], truth['total'])
# errors
try:
    Planner(tool_map={1: 12}).plan(generate(seqs, layers=4)[0]); assert False
except PlanError as e:
    print("  refused:", e)
try:
    Planner().plan(['G28', 'SPLICER_PRINT_START', 'G1 X10']); assert False
except PlanError as e:
    print("  refused:", e)
# preflight
pl = {'segments': [[1, 500.], [2, 50.], [3, 400.]], 'rates': [1.0, 3.5, 1.0]}
w = preflight(pl, {'min_segment': 80., 'max_rate': 2.2})
assert len(w) == 2, w
print("  preflight:", w)
# start G-code checks (verify): errors cancel the print, warnings only show
good = ['M190 S60', 'M109 S210', 'G28', 'SPLICER_PRINT_START', 'G92 E0', 'G1 X100 E20', 'T0', 'G1 X1 E5', 'T1', 'G1 X2 E5']
assert verify(good) == ([], []), verify(good)
early = ['SPLICER_PRINT_START', 'SET_SKEW CLEAR=1', 'M190 S60', 'M109 S210'] + good[4:]
assert verify(early) == ([], []), verify(early)                  # anywhere in the start G-code: the host asks to heat
cold = ['M109 S150', 'SPLICER_PRINT_START'] + good[4:]
assert verify(cold, 170.) == ([], []), verify(cold)
macro = ['PRINT_START BED=60 EXTRUDER=210', 'SPLICER_PRINT_START'] + good[4:]
assert verify(macro) == ([], []), verify(macro)
nomark = [l for l in good if l != 'SPLICER_PRINT_START']
e, w = verify(nomark)
assert len(e) == 1 and 'T0 T1' in e[0] and 'no SPLICER_PRINT_START' in e[0], e
single = ['M109 S210', 'T0', 'G1 X1 E5']                           # one colour, no P3: fine
assert verify(single) == ([], []), verify(single)
purge = ['M109 S210', 'M83', 'G1 X5 E15', 'SPLICER_PRINT_START', 'T0', 'G1 E1', 'T1', 'G1 E1']
e, w = verify(purge)
assert not e and len(w) == 1 and 'extrudes 15.0 mm on line 3' in w[0], (e, w)
absret = ['M109 S210', 'M82', 'G92 E0', 'G1 E-2', 'G1 E0', 'SPLICER_PRINT_START', 'T0', 'G1 E1', 'T1', 'G1 E2']
assert verify(absret) == ([], []), verify(absret)                  # retract + unretract is no extrusion
print("  verify:", verify(nomark)[0][0][:60], "...")
e, w = _verify(good)                                      # no SPLICER_PRINT_END: a warning, the print may run
assert not e and len(w) == 1 and 'no SPLICER_PRINT_END' in w[0], (e, w)
assert _verify(single) == ([], [])                        # one colour: no P3, nothing to end
# MMU leftovers: the PrusaSlicer settings (named) and the retraction depth itself are refused; no purge warns
mmu_cfg = ['; parking_pos_retraction = 92', '; cooling_tube_retraction = 91.5', '; cooling_tube_length = 5',
           '; extra_loading_move = -2', '; filament_cooling_moves = 0,0,4,0', '; retract_length_toolchange = 10,10',
           '; single_extruder_multi_material = 1', '; wipe_tower = 1', '; wiping_volumes_use_custom_matrix = 0',
           '; multimaterial_purging = 140', '; filament_purge_multiplier = 100%,100%']
unload = ['M109 S210', 'SPLICER_PRINT_START', 'M83', 'T0', 'G1 X10 E200', 'G1 E-.8', 'G1 E.8', 'G1 E-15',
          'G1 E-55.3', 'G1 E-15.8', 'G1 E-7.9', 'G1 E2', 'G1 E-10', 'T1', 'G1 E18', 'G1 X50 E63', 'G1 X10 E9',
          'G1 X20 E50']
e, w = verify(unload + mmu_cfg)
assert len(e) == 2 and not w, (e, w)
assert all(k in e[0] for k in ('parking_pos_retraction = 92', 'cooling_tube_retraction = 91.5',
                               'extra_loading_move = -2', 'filament_cooling_moves = 0,0,4,0')), e[0]
assert 'cooling_tube_length' not in e[0], e[0]           # no effect without cooling moves
assert 'pulled back up to 102.0 mm' in e[1] and 'first more than 15 mm on line 9' in e[1], e[1]
e, w = verify(unload)                                     # no settings block: the depth alone
assert len(e) == 1 and 'pulled back' in e[0], e
clean = ['; parking_pos_retraction = 0', '; cooling_tube_retraction = 0', '; cooling_tube_length = 0',
         '; extra_loading_move = 0', '; filament_cooling_moves = 0,0', '; retract_length_toolchange = 10,10',
         '; wipe_tower = 1', '; wiping_volumes_use_custom_matrix = 0', '; filament_purge_multiplier = 100%,100%']
tc = ['M109 S210', 'SPLICER_PRINT_START', 'M83', 'T0', 'G1 X10 E200', 'G1 E-.8', 'G1 E.8', 'G1 E-10', 'T1',
      'G1 X20 E68', 'G1 E-.8', 'G1 X30', 'G1 E.8']
assert verify(tc + clean + ['; multimaterial_purging = 140']) == ([], []), verify(tc + clean)
e, w = verify(tc + clean + ['; multimaterial_purging = 0'])
assert not e and len(w) == 1 and 'no purge' in w[0] and 'multimaterial_purging = 0' in w[0], (e, w)
e, w = verify(tc + clean[:-2] + ['; wiping_volumes_use_custom_matrix = 1', '; wiping_volumes_matrix = 0,140,0,0'])
assert not e and len(w) == 1 and 'wiping_volumes_matrix' in w[0], (e, w)
e, w = verify(tc + clean[:5] + ['; retract_length_toolchange = 20,20', '; multimaterial_purging = 140'])
assert len(e) == 1 and 'retract_length_toolchange = 20,20' in e[0], e       # the setting, the G-code only has 10
abs_tc = ['M109 S210', 'SPLICER_PRINT_START', 'M82', 'G92 E0', 'T0', 'G1 X10 E200', 'G1 E190', 'T1', 'G92 E0',
          'G1 E10', 'G1 X5 E70']                             # absolute E, G92 after the change
assert verify(abs_tc) == ([], []), verify(abs_tc)
print("  verify MMU:", verify(unload + mmu_cfg)[0][1][:70], "...")
# single-extruder tool change (PrusaSlicer): unload E-102 before T1, load +92 after it: the colours meet in the
# string at the furthest E before the change, not at the E of the T1 line
from planner import Planner
semm = ['M109 S210', 'SPLICER_PRINT_START', 'M83', 'T0', 'G1 X10 E200', 'G1 E-.8', 'G1 E.8',
        'G1 E-15', 'G1 E-55.3', 'G1 E-15.8', 'G1 E-7.9', 'G1 E2', 'G1 E-10', 'T1',
        'G1 E18', 'G1 X50 E63', 'G1 X10 E9', 'G1 X20 E2.24', 'G1 X30 E150']
p = Planner().plan(semm)
assert p['changes'][0][0] == 98. and p['peaks'] == [200.], (p['changes'], p['peaks'])
assert p['segments'] == [[1, 200.], [2, 140.24]] and p['total'] == 340.24, p['segments']
assert Planner(splice_offset=-10.).plan(semm)['segments'][0] == [1, 190.]
print("  single-extruder unload/load: joint at the furthest E %.0f (T1 line at net E %.0f)" % (p['peaks'][0], p['changes'][0][0]))
print("planner test OK")
