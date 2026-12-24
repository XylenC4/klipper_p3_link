# Splice plan from a G-code file: segments (input, length in printer filament mm) for the P3.
#
# The plan counts the filament the printer extrudes (net: retractions count back) from the SPLICER_PRINT_START
# line on (from the file start if there is none). A tool change T<n> ends the running segment; the joint is
# placed at the furthest E reached before the change plus `splice_offset` (negative: the new colour arrives
# earlier, inside the previous segment's end). Furthest, not the E at the T<n> line: material comes out of the
# nozzle only beyond the furthest point so far, and a single-extruder tool change (PrusaSlicer: ramming, unload
# E-90 and more before T<n>, the load after it) pulls the string back without using it. Consecutive segments of
# the same input are merged.
#
# Understood: G0/G1/G2/G3 with E, M82/M83 (absolute / relative E), G90/G91 (G91 makes E relative too),
# G92 E, T<n>, G10/G11 (firmware retract: net zero, ignored), slicer comments with the filament types
# (; filament_type = PLA;PETG  /  ; filament_settings_id ...). Feed rates give the E rate a segment needs.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import math, re
try:
    from . import tower as _tower
except ImportError:                     # used outside the package (simulation, tests)
    import tower as _tower

_WORD = re.compile(r'([A-Za-z])\s*([-+]?(?:\d+\.?\d*|\.\d+))')

class PlanError(Exception):
    pass

def parse_tool_map(text, default_inputs=8):
    # "0:1, 1:3" -> {0: 1, 1: 3}; missing tools: T<n> -> input n+1
    m = {}
    for part in (text or '').split(','):
        part = part.strip()
        if not part:
            continue
        t, i = part.split(':')
        m[int(t)] = int(i)
    return m

class Planner:
    def __init__(self, tool_map=None, splice_offset=0., start_marker='SPLICER_PRINT_START', n_inputs=8):
        self.tool_map = dict(tool_map or {})
        self.splice_offset = float(splice_offset)
        self.start_marker = start_marker.upper()
        self.n_inputs = n_inputs
    def input_of(self, tool):
        i = self.tool_map.get(tool, tool + 1)
        if not 1 <= i <= self.n_inputs:
            raise PlanError("tool T%d maps to input %d (1..%d)" % (tool, i, self.n_inputs))
        return i
    def plan(self, lines, tower=None, progress=None):
        # tower: [p3_tower] settings (tower.settings): the purge tower runs at its own speed (rates only)
        # progress: called with 0..1 every 4096 lines
        lines = list(lines)
        start = 0
        for k, raw in enumerate(lines):
            if raw.strip().upper().startswith(self.start_marker):
                start = k + 1
                break
        has_marker = start > 0
        materials = {}
        info = {}                   # slicer comments: filament diameters, first layer height
        abs_e = True                # Klipper default: M82
        e_last = 0.                 # last E value in the file's coordinates (absolute mode)
        feed = 1500.                # mm/min
        pos = [0., 0., 0.]
        abs_xyz = True
        used = 0.                   # net filament since the start
        peak = 0.                   # furthest net E so far: the string used up to here
        tool = None
        changes = []                # (E, tool): net E at the T<n> line (where the printer is: tool change anchor)
        peaks = []                  # furthest E before each change: where the colours meet in the string
        seg_time = [0.]             # extrusion time per segment (s)
        seg_e = [0.]
        moves = 0
        first_tool = None
        in_tower, layers = False, 0
        n_lines = max(1, len(lines))
        for k, raw in enumerate(lines):
            if progress is not None and not k & 0xfff:
                progress(k / float(n_lines))
            line = raw.split(';', 1)[0].strip()
            if raw.lstrip().startswith(';'):
                it = _tower.is_tower(raw.strip())
                in_tower = in_tower if it is None else it
                layers += raw.startswith(';LAYER_CHANGE')
                self._comment(raw, materials, info)
            if not line:
                continue
            counting = k >= start
            up = line.upper()
            cmd = up.split()[0]
            if re.match(r'^T\d+$', cmd):
                t = int(cmd[1:])
                if not counting:
                    tool = t
                    continue
                if first_tool is None:
                    tool = t            # nothing extruded yet: this is the first tool
                    continue
                if t != tool:
                    changes.append((used, t))
                    peaks.append(peak)
                    seg_time.append(0.)
                    seg_e.append(0.)
                    tool = t
                continue
            if cmd in ('M82',):
                abs_e = True
                continue
            if cmd in ('M83',):
                abs_e = False
                continue
            if cmd == 'G90':
                abs_xyz = True
                abs_e = True
                continue
            if cmd == 'G91':
                abs_xyz = False
                abs_e = False
                continue
            words = dict((w.upper(), float(v)) for w, v in _WORD.findall(line[len(cmd):]))
            if cmd == 'G92':
                if 'E' in words:
                    e_last = words['E']
                for a, n in enumerate('XYZ'):
                    if n in words:
                        pos[a] = words[n]
                continue
            if cmd not in ('G0', 'G1', 'G2', 'G3'):
                continue
            if 'F' in words:
                feed = words['F']
            new = list(pos)
            for a, n in enumerate('XYZ'):
                if n in words:
                    new[a] = words[n] if abs_xyz else pos[a] + words[n]
            dist = math.sqrt(sum((new[a] - pos[a]) ** 2 for a in range(3)))
            flat = new[:2] != pos[:2]
            if cmd in ('G2', 'G3') and ('I' in words or 'J' in words):
                dist *= 1.1         # arcs: a little longer than the chord (rate estimate only)
            pos = new
            if 'E' not in words:
                continue
            de = (words['E'] - e_last) if abs_e else words['E']
            if abs_e:
                e_last = words['E']
            if not counting:
                continue
            if tool is None:
                tool = 0
            if first_tool is None:
                first_tool = tool
            used += de
            peak = max(peak, used)
            moves += 1
            v = feed / 60.
            if tower and in_tower and flat and de > 0:
                v = tower['first_layer_speed' if layers <= 1 else 'speed'] or v
            t = (dist / v) if dist > 1e-9 else abs(de) / v
            if de > 0:
                seg_time[-1] += t
                seg_e[-1] += de
        if first_tool is None:
            raise PlanError("no extrusion after the start")
        segs = []
        last_e = 0.
        cur = first_tool
        joints = []
        for (e, t), pk in zip(changes, peaks):
            J = pk + self.splice_offset
            segs.append([self.input_of(cur), J - last_e])
            joints.append(J)
            last_e = J
            cur = t
        segs.append([self.input_of(cur), used - last_e])
        rates = [(seg_e[k] / seg_time[k]) if seg_time[k] > 0 else 0. for k in range(len(seg_e))]
        # merge consecutive segments of the same input (tool changes between tools mapped to one input)
        merged, mrates = [], []
        for s, r in zip(segs, rates):
            if merged and merged[-1][0] == s[0]:
                merged[-1][1] += s[1]
                mrates[-1] = max(mrates[-1], r)
            else:
                merged.append(list(s))
                mrates.append(r)
        for s in merged:
            if s[1] <= 0:
                raise PlanError("segment of input %d has %.1f mm (splice_offset too large?)" % (s[0], s[1]))
        mats, cols = {}, {}
        for t, name in materials.items():
            try:
                mats[self.input_of(t)] = name
            except PlanError:
                pass
        for t, c in (info.get('colours') or {}).items():
            try:
                i = self.input_of(t)
            except PlanError:
                continue
            if re.match(r'^#[0-9A-F]{6}([0-9A-F]{2})?$', c):
                cols.setdefault(i, c[:7])
        return {'segments': [[s[0], round(s[1], 2)] for s in merged], 'total': round(used, 2),
                'rates': [round(r, 3) for r in mrates], 'materials': mats, 'colours': cols, 'marker': has_marker,
                'extrusions': moves, 'changes': [[round(e, 3), t] for e, t in changes], 'first_tool': first_tool,
                'peaks': [round(p, 3) for p in peaks],
                'diameters': info.get('diameters', {}), 'first_layer': info.get('first_layer')}
    @staticmethod
    def _comment(raw, materials, info=None):
        m = re.match(r'^\s*;\s*filament_type\s*=\s*(.+)$', raw)
        if m:
            for t, name in enumerate(re.split(r'[;,]', m.group(1).strip())):
                if name.strip():
                    materials.setdefault(t, name.strip())
        if info is None:
            return
        m = re.match(r'^\s*;\s*filament_diameter\s*=\s*(.+)$', raw)
        if m and 'diameters' not in info:
            d = {}
            for t, v in enumerate(re.split(r'[;,]', m.group(1).strip())):
                try:
                    d[t] = float(v)
                except ValueError:
                    pass
            info['diameters'] = d
        m = re.match(r'^\s*;\s*filament_colou?r\s*=\s*(.+)$', raw)
        if m and 'colours' not in info:
            # every slot of the slicer's printer profile, used or not (PrusaSlicer); '' = none set
            info['colours'] = dict((t, c.strip().upper()) for t, c in enumerate(m.group(1).strip().split(';')))
        m = re.match(r'^\s*;\s*first_layer_height\s*=\s*([\d.]+)\s*$', raw)
        if m and 'first_layer' not in info:
            info['first_layer'] = float(m.group(1))

def plan_file(path, **kw):
    with open(path, 'r', errors='replace') as f:
        return Planner(**kw).plan(f)

# start G-code checks before a print (verify): the file must meet these, or the print is cancelled
_HEAT_PARAM = re.compile(r'\b(?:EXTRUDER|HOTEND|NOZZLE|EXTRUDER_TEMP|TEMP)\w*\s*=\s*(\d+(?:\.\d+)?)', re.I)

# PrusaSlicer settings that make the single extruder MM tool change pull the filament out of the hotend and push it
# back (MMU: park, swap, load). With the P3 the string is continuous: the unload/load only moves it back and forth
# (the joints end up wrong, the purge is eaten). (setting, label in PrusaSlicer, check(value) -> bad)
_SLICER_MMU = (
    ('parking_pos_retraction', 'Printer Settings > Single extruder MM setup > Filament parking position',
     lambda v: _num(v) != 0.),
    ('cooling_tube_retraction', 'Printer Settings > Single extruder MM setup > Cooling tube position',
     lambda v: _num(v) != 0.),
    ('extra_loading_move', 'Printer Settings > Single extruder MM setup > Extra loading distance',
     lambda v: _num(v) != 0.),
    ('filament_cooling_moves', 'Filament Settings > Advanced > Number of cooling moves',
     lambda v: any(_num(x) != 0. for x in v.split(','))),
)

def _num(v):
    try:
        return float(str(v).strip().rstrip('%'))
    except ValueError:
        return 0.

def slicer_config(lines):
    # the settings PrusaSlicer/SuperSlicer/OrcaSlicer append as '; key = value' comments (the last one wins)
    cfg = {}
    for raw in lines:
        if raw.startswith('; ') and ' = ' in raw:
            m = re.match(r'^; ([a-z][a-z0-9_]*) = (.*)$', raw.rstrip())
            if m:
                cfg[m.group(1)] = m.group(2)
    return cfg

def _purge_volume(cfg):
    # mm3 purged on the tower per tool change (PrusaSlicer 2.8+: multimaterial_purging x filament_purge_multiplier,
    # or the smallest off-diagonal entry of the custom matrix); None: not known
    if cfg.get('wipe_tower', '1').strip() == '0':
        return None
    if cfg.get('wiping_volumes_use_custom_matrix', '0').strip() == '1' and 'wiping_volumes_matrix' in cfg:
        vals = [_num(x) for x in cfg['wiping_volumes_matrix'].split(',')]
        n = int(round(len(vals) ** 0.5))
        if n * n == len(vals) and n >= 2:
            return min(vals[r * n + c] for r in range(n) for c in range(n) if r != c)
        return None
    if 'multimaterial_purging' in cfg:
        mult = [_num(x) for x in cfg.get('filament_purge_multiplier', '100%').split(',')] or [100.]
        return _num(cfg['multimaterial_purging']) * min(mult) / 100.
    return None

def verify(lines, min_extrude=170., start_marker='SPLICER_PRINT_START', max_retract=15., end_marker='SPLICER_PRINT_END',
           progress=None):
    """Prerequisites of a print file for the P3: (errors, warnings). Errors cancel the print.
    - a file with two or more tools (T<n>) needs SPLICER_PRINT_START, or it prints in one colour
    SPLICER_PRINT_START may stand anywhere in the start G-code: a nozzle that is not hot when the P3 is ready to load
    is asked for on the printer and on the P3 screen.
    - no MMU unload/load at the tool change: the PrusaSlicer settings in _SLICER_MMU must be 0, and no retraction
      in the print may go deeper than max_retract mm (also for files without the settings block)
    Warning only: extrusion before SPLICER_PRINT_START (the P3 has not loaded yet: it extrudes nothing useful);
    no purge on the wipe tower (the colour change lands in the part)"""
    marker = up_marker = None
    end_seen = False
    heat = heat_after = None
    extr = None
    tools = set()
    e_rel_m83, e_rel_g91 = False, False
    e_last = 0.
    net = peak = 0.                 # net filament; extrusion only beyond the furthest point so far (an
                                    # unretract after a retraction is none)
    deep = None                     # the deepest retraction after the marker: (mm, line)
    over = None                     # the first line pulling back more than max_retract
    a_rel, a_last, a_net, a_peak = False, 0., 0., 0.
    n_lines = max(1, len(lines))
    for k, raw in enumerate(lines):
        if progress is not None and not k & 0xfff:
            progress(k / float(n_lines))        # progress(0..1): every 4096 lines
        line = raw.split(';', 1)[0].strip()
        if not line:
            continue
        up = line.upper()
        cmd = up.split()[0]
        if re.match(r'^T\d+$', cmd):
            tools.add(int(cmd[1:]))
            continue
        if up.startswith(start_marker.upper()):
            if marker is None:
                marker = k + 1
            continue
        if up.startswith(end_marker.upper()):
            end_seen = True
            continue
        hot = None
        if cmd in ('M104', 'M109'):
            m = re.search(r'\b[SR]\s*(\d+(?:\.\d+)?)', up)
            hot = m is not None and float(m.group(1)) >= min_extrude
        elif not re.match(r'^[GM]\d', cmd):
            m = _HEAT_PARAM.search(up)
            hot = m is not None and float(m.group(1)) >= min_extrude
        if hot:
            if marker is None:
                heat = heat or (k + 1)
            elif heat_after is None:
                heat_after = k + 1
        if cmd in ('M82', 'M83', 'G90', 'G91', 'G92', 'G0', 'G1', 'G2', 'G3'):
            # E over the whole file (relative/absolute as set): how far back the filament is pulled
            if cmd in ('M82', 'M83'):
                a_rel = cmd == 'M83'
            elif cmd in ('G90', 'G91'):
                pass
            else:
                m = re.search(r'\bE\s*([-+]?(?:\d+\.?\d*|\.\d+))', up)
                if m and cmd == 'G92':
                    a_last = float(m.group(1))
                elif m:
                    v = float(m.group(1))
                    d = v if (a_rel or e_rel_g91) else v - a_last
                    if not (a_rel or e_rel_g91):
                        a_last = v
                    a_net += d
                    a_peak = max(a_peak, a_net)
                    if marker is not None and (deep is None or a_peak - a_net > deep[0]):
                        deep = (a_peak - a_net, k + 1)
                    if marker is not None and over is None and a_peak - a_net > max_retract:
                        over = k + 1
        if marker is not None:
            if cmd in ('G90', 'G91'):
                e_rel_g91 = cmd == 'G91'
            continue
        if cmd == 'M82':
            e_rel_m83 = False
        elif cmd == 'M83':
            e_rel_m83 = True
        elif cmd == 'G90':
            e_rel_g91 = False
        elif cmd == 'G91':
            e_rel_g91 = True
        elif cmd == 'G92':
            m = re.search(r'\bE\s*([-+]?[\d.]+)', up)
            if m:
                e_last = float(m.group(1))
        elif cmd in ('G0', 'G1', 'G2', 'G3'):
            m = re.search(r'\bE\s*([-+]?(?:\d+\.?\d*|\.\d+))', up)
            if m:
                v = float(m.group(1))
                if e_rel_m83 or e_rel_g91:
                    d = v
                else:
                    d, e_last = v - e_last, v
                net += d
                if net > peak + 0.01 and extr is None:
                    extr = (k + 1, net - peak)
                peak = max(peak, net)
    errs, warns = [], []
    if marker is None:
        if len(tools) >= 2:
            errs.append("the file uses %d tools (%s) but has no %s in the start G-code: the P3 would not run"
                        % (len(tools), ' '.join('T%d' % t for t in sorted(tools)), start_marker))
        return errs, warns
    cfg = slicer_config(lines)
    bad = ['%s = %s (%s)' % (key, cfg[key].strip(), label) for key, label, f in _SLICER_MMU
           if key in cfg and f(cfg[key])]
    if bad:
        errs.append("slicer set up for an MMU: the tool change pulls the filament out of the hotend and pushes it back,"
                    " with the P3 that moves the string back and forth and eats the purge; set to 0: " + '; '.join(bad))
    if deep is not None and deep[0] > max_retract:
        errs.append("the filament is pulled back up to %.1f mm (line %d; first more than %.0f mm on line %d): an MMU"
                    " unload at the tool change, or a too long (tool change) retraction"
                    % (deep[0], deep[1], max_retract, over))
    for key in ('retract_length_toolchange', 'retract_length'):
        if key in cfg and not bad and any(_num(x) > max_retract for x in cfg[key].split(',')):
            errs.append("%s = %s: at most %.0f mm with the P3" % (key, cfg[key].strip(), max_retract))
    if len(tools) >= 2 and not end_seen:
        warns.append("no %s in the end G-code: the P3 job ends only when the print completes (put it before the"
                     " heaters go off)" % (end_marker,))
    purge = _purge_volume(cfg) if len(tools) >= 2 else None
    if purge is not None and purge <= 0.:
        warns.append("no purge on the wipe tower (%s): each colour change lands in the part; set the purging volume"
                     " (Printer Settings > Single extruder MM setup > Purging volume, e.g. 140 mm3)"
                     % ('wiping_volumes_matrix' if cfg.get('wiping_volumes_use_custom_matrix', '').strip() == '1'
                        else 'multimaterial_purging = %s' % cfg.get('multimaterial_purging', '').strip()))
    if extr is not None:
        warns.append("the file extrudes %.1f mm on line %d, before %s on line %d: the P3 has not loaded the filament"
                    " yet; put %s before the purge line" % (extr[1], extr[0], start_marker, marker, start_marker))
    return errs, warns

def preflight(plan, caps):
    # warnings for the printer: segments the P3 cannot make (too short) or not in time (E rate above
    # what the buffer covers during a splice). caps = p3_job capabilities
    warn = []
    min_seg = caps.get('min_segment', 80.)
    max_rate = caps.get('max_rate', 0.)
    for k, (s, r) in enumerate(zip(plan['segments'], plan['rates'])):
        if 0 < k < len(plan['segments']) - 1 and s[1] < min_seg:
            warn.append("segment %d (input %d) is %.0f mm, the P3 needs at least %.0f" % (k + 1, s[0], s[1], min_seg))
        if max_rate and r > max_rate:
            warn.append("segment %d needs %.2f mm/s of filament, the P3 covers %.2f during a splice: the speed"
                        " is limited to %.0f %% while it splices" % (k + 1, r, max_rate, 100. * max_rate / r))
    return warn
