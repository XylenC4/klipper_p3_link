# Printer side of the P3 link: a state machine without I/O. The Moonraker component (or a simulation)
# feeds it the printer's and the P3's status and the macro calls, calls tick() regularly and sends what
# it queues: G-code for the P3 (out_p3) and for the printer (out_printer), messages for the user (msgs).
#
# Print:   SPLICER_PRINT_START (macro; the printer is paused) -> plan the file, send it, JOB_START -> the P3
#          prepares, the tip stops load_before_gears mm before the extruder -> automatic load: the extruder turns and
#          the P3 pushes, both slowly, until the encoder shows that the gears hold the filament (else again, up to
#          grab_retries, then the user is asked: SPLICER_LOAD_RETRY or cancel), then the printer pulls it to the
#          nozzle -> JOB_LOADED, RESUME -> JOB_SYNC with the printer's filament position
#          (T= when it was read, on the P3's clock), plan sent
#          ahead in chunks, tool changes re-anchor the plan (JOB_SHIFT for extrusion the file does not show),
#          speed limited while the P3 splices, slow down / pause when its buffer margin runs out, automatic
#          resume -> SPLICER_PRINT_END -> JOB_END, JOB_CUTOFF (no retraction; the rest is pulled out at the printer).
# Exchange: the P3 reports a filament exchange (status swap: runout or an input button) -> pause, nozzle to standby,
#          part fan full until it is there, a dialog follows the P3's steps (SPLICER_SWAP: eject, skip, load) -> the P3
#          has spliced the new filament on -> nozzle back to temperature, RESUME.
# First start: SPLICER_CALIBRATE -> two colours, the user pushes the tip to the extruder (SPLICER_PUSH), feeds with
#          SPLICER_FEED until the colour changes at the nozzle, SPLICER_COLOR_SEEN: encoder -> extruder and encoder ->
#          nozzle are stored (store['to_extruder'], store['path']); then the printer extrudes slowly (up to
#          cal_scale_max mm) while the P3 takes buffer_min references (no splice follows): store['scale'],
#          passed as JOB_START SCALE= (updated from the P3's fit at the end of every print).
# Buffer references: the P3 lists when buffer_min / buffer_max switched (ref_pending, its clock); this host
#          converts the time (clock offset from status queries, clock_sample) and answers with the printer's E
#          at that moment from its history of position reports (JOB_REF): no network delay in the scale fit.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import math, os, re, threading
try:
    from . import planner as _planner
    from . import tower as _tower
except ImportError:                     # used outside the package (simulation, tests)
    import planner as _planner
    import tower as _tower

DEFAULTS = {
    'sync_every': 0.5,          # s between JOB_SYNC
    'chunk_ahead': 6000.,       # plan sent this far (mm) ahead of the printer
    'chunk_max': 40,            # segments per JOB_ADD_SEGMENTS
    'load_speed': 5.,           # mm/s the printer pulls while loading (<= the P3 feed)
    'load_step': 10.,           # mm per load move
    # entering the extruder: the P3 stops the tip load_before_gears mm before the gears; then the extruder turns and
    # the P3 pushes the tip load_into_gears mm into them, both at grab_speed (filament mm/s); the extruder goes on for
    # grab_check mm: the encoder must show at least grab_min of those, else once more (the P3 up to grab_push further)
    'load_before_gears': 10.,
    'load_into_gears': 3.,
    'grab_speed': 2.,
    'grab_check': 10.,
    'grab_min': 0.5,
    'grab_retries': 2,
    'grab_push': 10.,
    'grab_over': 25.,           # pushes never fill the buffer more than this above full (the tip stands at the gears)
    'min_factor': 0.2,          # lowest speed factor (the P3 asks for a pause when that is too fast)
    'resume_level': 0.8,        # resume after a P3 pause with this share of the usable buffer
    'p3_timeout': 10.,          # s without P3 status: pause
    'anchor_threshold': 1.0,    # mm: tool change position differs more -> JOB_SHIFT
    # link calibration: the first piece is the shortest the P3 can splice (first_min) + cal_first_margin (cal_first:
    # when the P3 does not report it); then the P3 feeds cal_load_out mm past its encoder: just out of its outlet
    'cal_first': 200., 'cal_first_margin': 5., 'cal_second': 400., 'cal_load_out': 100.,
    # calibration: the user enters the length extruder -> nozzle, the printer extrudes by itself to cal_margin mm
    # before the point where the colour change is expected; the screen shows that point +- cal_margin
    'cal_margin': 10., 'cal_hotend': 140.,      # mm; cal_hotend: first suggestion for the length
    # end of a calibration: the P3 cuts off and asks to unclamp the tube; confirmed, the printer extrudes
    # cal_unload_extrude mm, retracts the filament cal_unload_extra mm behind the extruder gears (mm/s) and the
    # nozzle is switched off
    'cal_unload_extrude': 5., 'cal_unload_extra': 20., 'cal_unload_speed': 20.,
    # calibration, scale step: the printer extrudes slowly while the P3 takes buffer_min references (no splice
    # follows, so the buffer may run empty); stops after cal_scale_refs references spanning cal_scale_span mm of
    # E (a short span: 0.1 mm on a reference is 0.05 % of scale over 200 mm) or cal_scale_max mm
    'feed_keep': 3.,            # mm: extruder retraction while loading keeps this much in the gears
    'cal_scale_refs': 3, 'cal_scale_span': 500., 'cal_scale_max': 900., 'cal_scale_speed': 3., 'cal_scale_step': 10.,
    # exact buffer references: the P3 reports when buffer_min / buffer_max switched (its clock), this host
    # answers with the printer's E at that moment from its own history (JOB_REF); the clock offset comes from
    # status queries (the fastest round trips of the last clock_window s)
    'exact_refs': 1, 'clock_every': 2., 'clock_window': 120., 'hist_window': 90.,
    'load_trim': 3,             # after the load: up to this many corrections until the P3 encoder shows the tip at
                                # the nozzle (+ lead), so joints cut before loading match the ones cut after
    'load_short': 5.,           # mm the open-loop load stops short of the nozzle (the trim does the rest)
    'settle': 1.0,              # s: calibration reads the P3 encoder from a status that arrived this long after
                                # the last move (printer or P3) ended: the status was sent after it (link delay)
    'pause_cmd': 'PAUSE', 'resume_cmd': 'RESUME',
    'cancel_cmd': 'CANCEL_PRINT',   # the P3 job was stopped (STOP / JOB_ABORT), failed, or the P3 has an error
    'on_p3_error': 'cancel',        # a P3 error while printing (splice failed, cutter, runout, ...): cancel the
                                    # print, or 'pause' (the part so far stays, the user decides)
    'splice_offset': 0., 'tool_map': '', 'inputs': 8, 'lead': 0., 'short_margin': 3.,
    # the P3's last cut: so far past the plan that the tail is still end_margin mm in the extruder gears when the
    # print ends (END_OUT = gears->nozzle from the calibration + end_margin); not calibrated: the P3's end_out
    'end_margin': 50.,
    # the first piece must reach the P3's outgoing gear when it is cut (capabilities first_min, string mm): a first
    # colour change too early in the print cancels it with the size of a one-layer cuboid in the first filament
    # that adds the missing length (+ first_margin)
    'first_margin': 10.,
    # after SPLICER_PRINT_START the printer must report a running (or paused) print within this time, else the
    # print stopped before it started (the state change can fall between two status updates): restart or cancel
    'start_grace': 15.,
    # auto mode: once calibrated, the printer loads the filament to the nozzle and starts the print by itself;
    # nozzle: every extruder move of this host waits until the nozzle is within hot_margin of its target; a
    # target below the printer's min_extrude_temp is refused (nothing is extruded cold)
    'hot_margin': 5.,
    # filament exchange on the P3 while printing (a spool ran out, or an input button pressed): once the P3 has cut (or
    # at once when it does not need to), the print pauses (pause_cmd parks), the nozzle goes to swap_standby_temp
    # (never up), the part fan runs at swap_fan_speed until the nozzle is within swap_standby_margin of it, then back to
    # where it was; once the new filament is in (the P3 loads / splices it): the nozzle heats back meanwhile (M104),
    # when the P3 has spliced it on: M109 (waits for the rest), RESUME
    'swap_standby_temp': 150., 'swap_fan_speed': 1.0, 'swap_standby_margin': 3.,
    # swap_mode 'slow' (default): no pause, the print goes on at swap_speed (speed factor) from the cut until the new
    # filament is spliced on (the P3 drives the rest out and loads the new filament by itself); the pause above only
    # if the buffer gets down to swap_reserve mm of usable filament first (or the P3 says it is empty). 'pause': always
    # the pause
    'swap_mode': 'slow', 'swap_speed': 0.10, 'swap_reserve': 15.,
    # swap_match 1: a runout while printing goes on with another input of the same colour (the print file's
    # filament_colour, every slicer slot) and material (filament_type) that has filament, at once, as "use another
    # input" (it takes all remaining pieces of the empty one); the slicer's slots have to match the spools on the P3.
    # At the print start the printer and the P3 screen show which inputs stand in for which: Acknowledge (the P3 loads
    # them to their park positions while it prepares) or Abort (the print is cancelled). No such input: the usual
    # exchange. 0 (default): off
    'swap_match': 0,
    # Klipper's idle_timeout also runs while paused (heaters and motors off: the print cannot resume): this long during
    # the exchange, then the printer's own [idle_timeout] again (0: left as it is)
    'swap_idle_timeout': 3600.,
}

_TEMP_CMD = re.compile(r'^\s*M10[49]\b[^;]*?\b[SR](\d+(?:\.\d+)?)', re.I)
def _file_temp(lines, mn):
    # the print file's nozzle temperature: the first M104 / M109 S|R at or above min_extrude_temp
    for raw in lines:
        m = _TEMP_CMD.match(raw)
        if m and float(m.group(1)) >= mn:
            return float(m.group(1))
    return None

class Core:
    def __init__(self, cfg=None, store=None):
        self.cfg = dict(DEFAULTS)
        self.cfg.update(cfg or {})
        self.store = store if store is not None else {}
        self._prep = None                   # (file key, prepare() result): the file check and the start share it
        self.prep_events = []               # pre-processing progress lines for the console (sent by the component)
        self._prep_lock = threading.Lock()
        self.planner = _planner.Planner(tool_map=_planner.parse_tool_map(self.cfg['tool_map']),
                                        splice_offset=self.cfg['splice_offset'], n_inputs=int(self.cfg['inputs']))
        self.p3 = None
        self.p3_time = None
        self.pr = {}
        self.out_p3 = []
        self.out_printer = []
        self.msgs = []
        self.hist = []                  # [(host time, live E)] as the printer reported it
        self.clock = []                 # [(host time, round trip, P3 clock - host clock)]
        self.clock_asked = -1e9
        self.refs_done = {}             # (id, P3 time) -> host time answered
        self.sync_base = None           # live E of the P3 job's E = 0 (None: no JOB_SYNC now)
        self.ref_log = []               # [(id, estimate-free E sent)] (tests)
        self.now = 0.
        self.idle_since = None          # printer not busy since (host time)
        self._reset()
    def _reset(self):
        self.state = 'idle'
        self.file_temp = None       # nozzle temperature of the print file (first M104 / M109)
        self.start_t = None         # SPLICER_PRINT_START time
        self.start_sig = None       # (JOB_START line, segments) of the job the P3 prepares
        self.job_file = ''          # its print file
        self.spares = {}            # swap_match, acknowledged: {used input: [inputs of the same filament]}
        self.match_pending = None   # (path, now) while the print start waits for the swap_match answer
        self.gone = False           # the print stopped before it started; the P3 keeps the job
        self.gone_prompt = False    # 'restart or cancel' dialog shown
        self.load_ready = None          # P3 ready and nozzle hot since
        self.load_prompt = False        # 'the extruder did not take the filament' dialog shown
        self.cold_prompt = False    # 'hotend too cold' dialog shown
        if not hasattr(self, 'req_session'):
            self.req_session, self.req_last = None, 0     # P3 screen requests handled (not per job)
            self.unclamp_prompt = False     # 'unclamp the tube' dialog shown (the P3 cut-off waits, not per job)
        self.plan = None
        self.sent = 0               # segments sent
        self.sent_e = 0.
        self.e0 = None
        self.max_e = 0.
        self.last_sync = -1e9
        self.factor = 1.            # our speed factor (dynamic part)
        self.rate_hist = []         # [(t, E, sum of speed factor x s)] of the last 30 s
        self.sent_hist = []         # [(t, speed factor)] this host sent lately
        self.sent_factor = None
        self.pf_seen = None             # printer speed factor last seen
        self.user_factor = 1.
        self.swap_factor = None     # speed factor while a filament exchange runs without a pause (swap_mode slow)
        self.last_adjust = -1e9
        self.feed_seen = None           # P3 feed_stall number already handled
        self.feed_paused = False        # the feed-check pause has reached the printer
        self.paused_by_p3 = False
        self.paused_reason = ''
        self.load = {}
        self.tool_changes = 0
        self.cur_tool = None
        self.shift = 0.
        self.warnings = []
        self.error = ''
        self.cal = {}
        self.unload_sent = False
        self.end_sent = False
        self.lost = False
        self.sync_base = None
        self.swap = None                # filament exchange this host follows: {'n', 'input', 'paused', ...}
        self.swap_seen = 0              # n of the last exchange taken up
    # ---- inputs
    def on_p3_status(self, st, now):
        self.p3 = st
        self.p3_time = now
        self._check_path_cal()
    def on_printer_status(self, st):
        self.pr.update(st)
    def on_live_e(self, t, e):
        # every position report of the printer (motion_report live_position), stamped when it arrived
        h = self.hist
        if h and t <= h[-1][0]:
            return
        h.append((t, e))
        if h[0][0] < t - self.cfg['hist_window'] - 10.:
            del h[:len([x for x in h if x[0] < t - self.cfg['hist_window']])]
    # ---- clock offset to the P3 (NTP style: query sent at h0, answered with the P3's eventtime, back at h1)
    def clock_due(self, now):
        if now - self.clock_asked < self.cfg['clock_every']:
            return False
        self.clock_asked = now
        return True
    def clock_sample(self, h0, h1, p3t):
        if h1 < h0:
            return
        self.clock.append((h1, h1 - h0, p3t - 0.5 * (h0 + h1)))
        self.clock = [c for c in self.clock if c[0] >= h1 - self.cfg['clock_window']]
    def clock_offset(self):
        # (P3 clock - host clock, round trip of the sample used) or None
        if not self.clock:
            return None
        best = min(self.clock, key=lambda c: c[1])
        return best[2], best[1]
    def _e_hist(self, t):
        # the printer's live E at host time t: None if not (yet) inside the history; False if too old
        h = self.hist
        if not h or t > h[-1][0]:
            return None
        if t < h[0][0]:
            return False
        lo, hi = 0, len(h) - 1
        while hi - lo > 1:
            m = (lo + hi) // 2
            if h[m][0] <= t:
                lo = m
            else:
                hi = m
        (t0, e0), (t1, e1) = h[lo], h[hi]
        if t1 - t0 > 2.:
            return False                # a gap in the reports (link to Klipper): no exact answer
        return e0 + (e1 - e0) * (t - t0) / max(1e-9, t1 - t0)
    def _sync(self, e_live=None):
        # JOB_SYNC with the latest printer E, stamped on the P3's clock when the offset is known
        if self.hist and e_live is None:
            t, e = self.hist[-1]
        else:
            t, e = None, (self.pr.get('live_e', 0.) if e_live is None else e_live)
        line = 'JOB_SYNC E=%.2f' % (e - self.sync_base,)
        off = self.clock_offset()
        if t is not None and off is not None and self.cfg['exact_refs']:
            line += ' T=%.3f' % (t + off[0],)
        self._p3(line)
        return e - self.sync_base
    def _answer_refs(self, now):
        # buffer references the P3 waits for: the printer's E at that moment, from the history
        if not self.cfg['exact_refs'] or self.sync_base is None:
            return
        off = self.clock_offset()
        if off is None:
            return
        for rid, pt in (self._job().get('ref_pending') or []):
            key = (rid, pt)
            if key in self.refs_done:
                continue
            e = self._e_hist(pt - off[0])
            if e is None:
                continue                # not yet reported by the printer: next tick
            self.refs_done[key] = now
            if e is False:
                continue
            self._p3('JOB_REF ID=%d E=%.3f' % (rid, e - self.sync_base))
            self.ref_log.append((rid, round(e - self.sync_base, 3)))
        if len(self.refs_done) > 200:
            self.refs_done = dict(sorted(self.refs_done.items(), key=lambda kv: kv[1])[-100:])
    def _msg(self, m):
        self.msgs.append(m)
    def _error(self, m):
        # red on the console ('!! ')
        self.msgs.append('!! ' + m)
    def _p3(self, line):
        self.out_p3.append(line)
    def _printer(self, line):
        if line.startswith('G1 E'):
            w = self._hot_wait()
            if w:
                self.out_printer.append(w)
        self.out_printer.append(line)
    # nozzle temperature (printer status temp / target / min_extrude; unknown in the simulation: no checks)
    def _hot(self, what):
        tgt = self.pr.get('target')
        if tgt is None:
            return
        mn = self.pr.get('min_extrude') or 170.
        if tgt < mn:
            raise RuntimeError("%s: the nozzle is not heated (target %.0f C, extruding needs %.0f C): heat it first"
                               % (what, tgt, mn))
    def _hot_wait(self):
        tgt, temp = self.pr.get('target'), self.pr.get('temp')
        if tgt is None or temp is None or tgt < (self.pr.get('min_extrude') or 170.):
            return None
        if temp >= tgt - self.cfg['hot_margin']:
            return None
        return 'TEMPERATURE_WAIT SENSOR=extruder MINIMUM=%.0f' % (tgt - self.cfg['hot_margin'],)
    def _heating_note(self):
        tgt, temp = self.pr.get('target'), self.pr.get('temp')
        if self._hot_wait():
            return ' after the nozzle is hot (%.0f / %.0f C)' % (temp, tgt)
        return ''
    def _job(self):
        return self.p3 or {}
    def calibrated(self):
        return self.store.get('path') is not None and self.store.get('to_extruder') is not None
    def _check_path_cal(self):
        # another path calibration on the P3 than the one the stored lengths were measured with: not calibrated any
        # more. The scale stays as the start value (every print measures it again). Never during a job.
        pid = self._job().get('path_cal_id')
        if pid is None or self.state not in ('idle', 'done', 'error', 'cancelled'):
            return                          # no full status yet, or a job runs
        if self.calibrated() and (not pid or self.store.get('path_cal_id') != pid):
            self.store['last_hotend'] = round(self.store['path'] - self.store['to_extruder'], 1)
            for k in ('to_extruder', 'path', 'path_cal_id'):
                self.store.pop(k, None)
            self._msg('P3: new path calibration, the printer link calibration is reset: calibrate it again before'
                      ' the next print')
    def cal_missing(self, link=True):
        """Why a print (link=False: a link calibration) cannot start yet, None: calibrated."""
        pid = self._job().get('path_cal_id')
        if pid is None:
            return 'P3: no calibration status from the P3 (not connected, Klipper not ready or an old P3 plugin)'
        if not pid:
            return 'P3: no complete path calibration: run Menu > Path calibration on the P3 first'
        if link and (not self.calibrated() or self.store.get('path_cal_id') != pid):
            return ('P3: the printer link is not calibrated since the last path calibration: run Menu > Extruder'
                    ' calibration or Printer link calibration on the P3 first')
        return None
    # ---- print
    def splice_offset(self):
        """The splice offset the next plan uses: the P3's (Menu > Splice offset), else splice_offset here."""
        v = (self._job().get('splice_offset') or {}).get('next')
        return float(v) if v is not None else float(self.cfg['splice_offset'])
    def prepare(self, path, offset=None, report=False):
        """File checks and splice plan of a print file -> {'error'} or {'plan', 'warns',
        'file_temp'}. Seconds on a Raspberry Pi 3: the component runs it in a thread (Moonraker's loop keeps
        answering its websockets); the result is kept per file (path, size, mtime), so the file check at the
        print start and SPLICER_PRINT_START compute it once."""
        offset = self.splice_offset() if offset is None else float(offset)
        if not isinstance(path, str):
            return self._prepare_lines(list(path), offset)
        st = os.stat(path)
        key = (path, st.st_size, st.st_mtime, self.calibrated(), repr(self.pr.get('tower')), offset,
               (self._job().get('capabilities') or {}).get('min_segment'), self.store.get('scale'))
        with self._prep_lock:
            if self._prep is not None and self._prep[0] == key:
                return self._prep[1]
            rep = self._prep_reporter(os.path.basename(path)) if report else None
            if rep:
                rep(0.)
            with open(path, 'rb') as f:
                data = f.read()
            res = self._prepare_lines(data.decode('utf-8', 'replace').splitlines(), offset, rep)
            cfg = _tower.settings(self.pr.get('tower'))
            if 'plan' in res and cfg and res['plan']['changes']:
                res['tower'] = _tower.scan(data, cfg, self.planner.start_marker)
            if rep:
                rep(1.)
            self._prep = (key, res)
            return res
    def _prep_reporter(self, name):
        # progress(0..1) -> a console line and JOB_PREP for the P3 screen at every new 10 % step
        # Klipper's G-code parser: no '"' inside the quoted value, and ';', '#', '*' end the line
        name = name.replace('"', "'").replace(';', ',').replace('#', '_').replace('*', '_')
        last = [-1]
        def rep(frac):
            pct = min(100, int(frac * 100. + 1e-9) // 10 * 10)
            if pct <= last[0]:
                return
            last[0] = pct
            self.prep_events.append('P3: preparing %s: %d %%' % (name, pct))
            self._p3('JOB_PREP PERCENT=%d FILE="%s"' % (pct, name))
        return rep
    def _prepare_lines(self, lines, offset, rep=None):
        mn = self.pr.get('min_extrude') or 170.
        self.planner.splice_offset = offset
        # progress: the start G-code check ~1/3 of the time, the plan ~2/3 (measured, 420 k lines)
        errors, warns = _planner.verify(lines, mn, self.planner.start_marker,
                                        progress=rep and (lambda f: rep(0.35 * f)))
        if errors:
            return {'error': '; '.join(errors)}
        try:
            plan = self.planner.plan(lines, _tower.settings(self.pr.get('tower')),
                                     progress=rep and (lambda f: rep(0.35 + 0.6 * f)))
        except RuntimeError as e:
            return {'error': str(e)}
        short = self.first_short(plan) or self.short_pieces(plan)
        if short:
            return {'error': short}
        mark = self.planner.start_marker.upper()
        return {'plan': plan, 'warns': warns, 'file_temp': _file_temp(lines, mn), 'offset': offset,
                'uses_p3': any(x.strip().upper().startswith(mark) for x in lines)}
    def _send_tower(self, prep):
        # the purge tower's places in the print file to Klipper's [p3_tower] (none without that section)
        if self.pr.get('tower') is None:
            return
        tw = prep.get('tower')
        for line in _tower.commands(tw):
            self._printer(line)
        cfg = _tower.settings(self.pr['tower'])
        if not tw or not (tw['tower'] or tw['first']):
            return
        what = []
        if cfg['speed'] and tw['tower']:
            what.append('%.0f mm/s (%.1f mm3/s)' % (cfg['speed'], cfg['speed'] * tw['flow']))
        if tw['heat']:
            what.append('%.0f C at %d colour changes' % (cfg['temperature'], len(tw['heat'])))
        if what:
            self._msg('P3: purge tower at ' + ', '.join(what))
    def on_print_start(self, path, now=0., prep=None):
        if self.gone and self.state == 'prepare':
            return self._resume_job(path, now, prep)
        if self.state not in ('idle', 'done', 'error'):
            if self._job().get('state') in (None, 'idle') and not self.state.startswith('cal'):
                # the P3 has no job: what the link still holds is over (a print that ended without
                # SPLICER_PRINT_END, a cancel the P3 finished by itself, a P3 restart)
                self._msg('P3: the previous job is over (link state %s), starting the new one' % (self.state,))
                self.state = 'idle'
            else:
                raise RuntimeError("P3: busy (%s)" % (self.state,))
        if self._job().get('state') not in (None, 'idle'):
            raise RuntimeError("P3: the P3 job is %s (finish or reset it first)" % (self._job().get('state'),))
        missing = self.cal_missing()
        if missing:
            raise RuntimeError(missing)
        prep = prep or self.prepare(path)
        if 'error' in prep:
            raise RuntimeError(prep['error'])
        plan = prep['plan']
        plan['splice_offset'] = prep.get('offset', self.cfg['splice_offset'])
        self._reset()
        self.file_temp = prep['file_temp']
        if abs(plan['splice_offset'] - float(self.cfg['splice_offset'])) > 1e-6:
            self._msg('P3: splice offset %+.1f mm (set on the P3; splice_offset here %+.1f)'
                      % (plan['splice_offset'], float(self.cfg['splice_offset'])))
        for w in prep['warns']:
            self._msg('P3 file: ' + w)
        self.plan = plan
        self._send_tower(prep)
        caps = self._job().get('capabilities') or {}
        self.warnings = _planner.preflight(plan, caps)
        for w in self.warnings:
            self._msg('P3 plan: ' + w)
        if self.cfg['swap_match']:
            groups, empty = self._spare_groups(plan)
            if groups:
                self.spares = groups
                self.match_pending = (path, now)
                self.state = 'match_ask'
                self._match_ask(groups, empty)
                return
            self._msg('P3: automatic filament exchange (swap_match) is on, but no other input has the colour and'
                      ' material of one this print uses%s: a runout gets the usual exchange'
                      % (' (with filament)' if empty else '',))
        self._begin_job(path, now)
    def _begin_job(self, path, now):
        plan = self.plan
        self._send_chunk(0.)
        line = self._start_line(plan, path)
        self._p3(line)
        self.state = 'prepare'
        self.start_t = now
        self.start_sig = (line, [list(x) for x in plan['segments']])
        self.job_file = self.pr.get('filename') or (os.path.basename(path) if isinstance(path, str) else '')
        self._msg('P3: %d segments, %.0f mm of filament; the P3 prepares the first splices'
                  % (len(plan['segments']), plan['total']))
    def _start_line(self, plan, path):
        mats = ','.join('%d:%s' % (i, m.replace(' ', '_')) for i, m in sorted(plan['materials'].items()))
        # (a print only starts calibrated; without: the P3's own load_out)
        load_out = max(0., self.store['to_extruder'] - self.cfg['load_before_gears']) if self.calibrated() else None
        line = 'JOB_START SPLICE_OFFSET=%.1f' % (plan.get('splice_offset', 0.),)
        if mats:
            line += ' MATERIALS=%s' % (mats,)
        if self.cfg['lead']:
            line += ' LEAD=%.1f' % (self.cfg['lead'],)
        if load_out is not None:
            line += ' LOAD_OUT=%.1f' % (load_out,)
        if self.store.get('scale'):
            line += ' SCALE=%.5f' % (self.store['scale'],)
        if self.calibrated():
            line += ' TO_EXTRUDER=%.1f PATH=%.1f' % (self.store['to_extruder'], self.store['path'])
            line += ' END_OUT=%.1f' % (self.end_out(),)
        spares = sorted(set(k for v in self.spares.values() for k in v))
        if spares:
            line += ' SPARES=%s' % (','.join(str(k) for k in spares),)
        name = os.path.basename(path) if isinstance(path, str) else ''
        if name:
            line += ' NAME=%s' % (''.join(c if c.isalnum() or c in '._-' else '_' for c in name)[:40],)
        return line
    def _resume_job(self, path, now, prep=None):
        # the print was started again after it stopped before it started: the P3 still has the job; same file and
        # parameters -> it goes on with it (no new JOB_START), else refused
        job_off = (self._job().get('splice_offset') or {}).get('job')
        if job_off is None and self.plan:
            job_off = self.plan.get('splice_offset')
        if prep is None or (job_off is not None and abs(prep.get('offset', job_off) - job_off) > 1e-6):
            prep = self.prepare(path, job_off)       # the prepared job's offset, not the one set for the next print
        if 'error' in prep:
            raise RuntimeError(prep['error'])
        plan = dict(prep['plan'], splice_offset=prep.get('offset', 0.))
        sig = (self._start_line(plan, path), [list(x) for x in plan['segments']])
        if sig != self.start_sig:
            self.gone_prompt = False                # the dialog again
            raise RuntimeError('the P3 has the job of %s prepared and this print differs from it: restart that'
                               ' print or cancel the P3 job (SPLICER_UNLOAD) first' % (self.job_file or 'a print',))
        self.gone = False
        self._close_gone_prompt()
        self._send_tower(prep)
        self.start_t = now
        self.cold_prompt = False
        self._msg('P3: the job for this print is already prepared: it goes on (SPLICER_PRINT_START skipped on the P3)')
    def _unclamp_check(self):
        # the P3's cut-off could not push the cut piece out (the printer holds the string): ask to unclamp the tube
        if (self._job().get('step') or '') == 'unclamp':
            if not self.unclamp_prompt:
                self.unclamp_prompt = True
                r = lambda m: self._printer('RESPOND TYPE=command MSG="action:%s"' % (m,))
                self._msg('P3: the cut piece cannot leave the P3 while the printer holds the filament: unclamp the'
                          ' filament tube at the P3, then SPLICER_PUSH (or the button on the P3 screen)')
                r('prompt_begin P3: unclamp the filament tube')
                r('prompt_text The input is parked. The cut piece is still in the P3 and the printer holds the'
                  ' filament: unclamp the filament tube at the P3, then confirm: the P3 pushes the piece out'
                  ' completely.')
                if self.state == 'cal_finish':
                    r('prompt_text After that the printer retracts the filament behind the extruder and switches the'
                      ' nozzle off.')
                r('prompt_footer_button Tube unclamped: push out|SPLICER_PUSH|primary')
                r('prompt_show')
        else:
            self._close_unclamp_prompt()
    def _close_unclamp_prompt(self):
        if self.unclamp_prompt:
            self.unclamp_prompt = False
            self._printer('RESPOND TYPE=command MSG="action:prompt_end"')
    def _close_gone_prompt(self):
        if self.gone_prompt:
            self.gone_prompt = False
            self._printer('RESPOND TYPE=command MSG="action:prompt_end"')
    def _gone_dialog(self):
        name = self.job_file
        r = lambda m: self._printer('RESPOND TYPE=command MSG="action:%s"' % (m,))
        self._error('P3: the print stopped before it started; the P3 keeps its job for %s: restart the print (it goes'
                    ' on with the prepared job) or cancel the P3 job (SPLICER_UNLOAD: the filament is cut off)'
                    % (name or 'it',))
        r('prompt_begin P3: the print stopped before it started')
        r('prompt_text The P3 has the job for %s prepared. Restart the print: the P3 goes on with it (same file and'
          ' settings). Cancel: the P3 job ends and the filament is cut off.' % (name or 'the print',))
        if name and not any(c in name for c in ' "\\'):
            r('prompt_footer_button Restart print|SDCARD_PRINT_FILE FILENAME=%s|primary' % (name,))
        r('prompt_footer_button Cancel|SPLICER_UNLOAD|error')
        r('prompt_show')
    def first_short(self, plan, need=None):
        # None, or the error for a first segment too short for the P3 (first piece < first_min string) with the
        # cuboid that fixes it: one layer high, in the first filament, area = missing filament volume / layer
        if need is None:
            need = (self._job().get('capabilities') or {}).get('first_min')
        segs = plan.get('segments') or []
        if not need or len(segs) < 2:
            return None
        scale = self.store.get('scale') or 1.
        have = self.cfg['lead'] + scale * segs[0][1]
        if have >= need:
            return None
        miss = (need + self.cfg['first_margin'] - have) / scale          # printer filament mm
        tool = plan.get('first_tool') or 0
        dia = (plan.get('diameters') or {}).get(tool) or 1.75
        h = plan.get('first_layer') or 0.2
        vol = miss * math.pi * dia * dia / 4.
        side = int(math.ceil(math.sqrt(vol / h)))
        return ("the first colour change comes too early: %.0f mm of filament before it (%.0f mm of string), the P3"
                " needs %.0f mm of string for the first piece. Add a cuboid of %d x %d mm, %.2f mm high (layer one"
                " only), in filament %d (T%d, P3 input %d) to the plate and slice again (adds %.0f mm of filament,"
                " %.0f mm3)" % (segs[0][1], have, need, side, side, h, tool + 1, tool, segs[0][0], miss, vol))
    def short_pieces(self, plan, need=None):
        # None, or the error for colour pieces (not the first, not the last) shorter than the P3 makes (min_segment,
        # string mm = scale * E) with the purge volume per colour change that fixes it
        if need is None:
            need = (self._job().get('capabilities') or {}).get('min_segment')
        segs = plan.get('segments') or []
        if not need or len(segs) < 3:
            return None
        scale = self.store.get('scale') or 1.
        short = [(k + 1, s[0], s[1]) for k, s in enumerate(segs) if 0 < k < len(segs) - 1 and scale * s[1] < need]
        if not short:
            return None
        lo = min(x[2] for x in short)
        miss = need / scale - lo + self.cfg['short_margin']             # printer filament mm on every change
        dia = max((plan.get('diameters') or {}).values() or [1.75])
        vol = miss * math.pi * dia * dia / 4.
        shown = ', '.join('%d (input %d) %.0f mm' % (k, i, scale * e) for k, i, e in short[:8])
        return ("%d colour piece%s shorter than the P3 makes (at least %.0f mm of filament): piece %s%s. The purge per"
                " colour change is too small for this file: raise the slicer's flushing volumes by at least %.0f mm3"
                " (%.0f mm of filament) and slice again" % (len(short), 's are' if len(short) > 1 else ' is', need,
                shown, ' ...' if len(short) > 8 else '', math.ceil(vol / 10.) * 10., miss))
    def end_out(self):
        # string past the plan's end at the last cut: the gears->nozzle part of the path plus end_margin, so the
        # extruder still grips the tail at the end of the print
        return max(0., self.store['path'] - self.store['to_extruder']) + self.cfg['end_margin']
    def _send_chunk(self, e):
        segs = self.plan['segments']
        while self.sent < len(segs) and (self.sent == 0 or self.sent_e - e < self.cfg['chunk_ahead']):
            part = segs[self.sent:self.sent + int(self.cfg['chunk_max'])]
            self.sent += len(part)
            self.sent_e += sum(s[1] for s in part)
            last = 1 if self.sent >= len(segs) else 0
            self._p3('JOB_ADD_SEGMENTS SEGMENTS=%s LAST=%d' % (','.join('%d:%.2f' % (s[0], s[1]) for s in part), last))
            if self.state != 'idle':
                break
    def on_tool(self, tool, e_cmd):
        # tool change reached in the file: commanded E there vs the plan -> extrusion outside the plan
        if self.state != 'printing' or self.e0 is None or not self.plan:
            return
        if self.cur_tool is None:
            self.cur_tool = self.plan.get('first_tool', 0)
        if tool == self.cur_tool:
            return                          # the start tool selected again (slicers do after their start code)
        self.cur_tool = tool
        ch = self.plan['changes']
        k = self.tool_changes
        self.tool_changes += 1
        if k >= len(ch):
            return
        extra = (e_cmd - self.e0) - ch[k][0] - self.shift
        if abs(extra) > self.cfg['anchor_threshold']:
            self.shift += extra
            self._p3('JOB_SHIFT E=%.2f' % (extra,))
            self._msg('P3: %.1f mm extruded outside the file before tool change %d: plan shifted' % (extra, k + 1))
    def on_print_end(self):
        # no retraction: the P3 cuts the string off after JOB_END
        if self.state not in ('printing',):
            return
        self._p3('JOB_SYNC E=%.2f' % (self.max_e,))
        self._keep_scale()
        self._p3('JOB_END')
        self.state = 'ending'
    def _keep_scale(self):
        # a scale the P3 fitted during the print: the start value of the next one
        j = self._job()
        fit = j.get('fit')
        # the P3 only fits from enough references (3, or 2 far apart) and warns when the scale is out of range
        if fit and fit.get('n', 0) >= 2 and not (j.get('warnings') or {}).get('scale'):
            self.store['scale'] = round(float(j['scale']), 5)
    def _cold_dialog(self, tgt, mn):
        t = self.file_temp or 0.
        r = lambda m: self._printer('RESPOND TYPE=command MSG="action:%s"' % (m,))
        r('prompt_begin P3: heat the nozzle for loading')
        r('prompt_text The P3 is ready to load, but the nozzle is at target %.0f C (extruding needs %.0f C).'
          ' Heat it up (loading continues once it is hot) or cancel the print.' % (tgt, mn))
        if t >= mn:
            r('prompt_footer_button Heat to %.0f C|M104 S%.0f|primary' % (t, t))
        r('prompt_footer_button Cancel print|%s|error' % (self.cfg['cancel_cmd'],))
        r('prompt_show')
    def on_cancel(self):
        if self.state == 'prepare':
            # the print stopped before it started: the P3 keeps the job, the user restarts the print or cancels
            self.gone = True
            return
        self._end_job()
    def _end_job(self):
        if self.state == 'match_ask':
            self._printer('RESPOND TYPE=command MSG="action:prompt_end"')
            self._p3('JOB_MATCH_ASK CLEAR=1')
            self.match_pending = None
        self._close_gone_prompt()
        self._drop_swap()
        self.gone = False
        if self.cold_prompt:
            self.cold_prompt = False
            self._printer('RESPOND TYPE=command MSG="action:prompt_end"')
        self._close_load_prompt()
        if self.state in ('prepare', 'loading', 'printing', 'load_failed'):
            if self.state == 'printing':
                self._p3('JOB_SYNC E=%.2f' % (self.max_e,))
            self._p3('JOB_END')
            self.state = 'cancelled'
            self._msg('P3: print cancelled. SPLICER_UNLOAD: the P3 cuts the filament off')
    def _load_dialog(self, why):
        r = lambda m: self._printer('RESPOND TYPE=command MSG="action:%s"' % (m,))
        self._error('P3: the extruder did not take the filament (%s): check the tip at the extruder, then'
                    ' SPLICER_LOAD_RETRY or cancel the print' % (why,))
        r('prompt_begin P3: the extruder did not take the filament')
        r('prompt_text Check the filament at the extruder (tip bent, gears open?). Try again: the extruder turns'
          ' slowly and the P3 pushes once more. Cancel: the P3 cuts the filament off with SPLICER_UNLOAD.')
        r('prompt_footer_button Try again|SPLICER_LOAD_RETRY|primary')
        r('prompt_footer_button Cancel print|%s|error' % (self.cfg['cancel_cmd'],))
        r('prompt_show')
        self.load_prompt = True
    def _close_load_prompt(self):
        if self.load_prompt:
            self.load_prompt = False
            self._printer('RESPOND TYPE=command MSG="action:prompt_end"')
    def cmd_load_retry(self):
        if self.state != 'load_failed':
            raise RuntimeError("SPLICER_LOAD_RETRY: the printer is not waiting to load again (%s)" % (self.state,))
        self._hot('SPLICER_LOAD_RETRY')
        self._close_load_prompt()
        self.state = 'loading'
        self.load = {'retries': 0, 'cmd': None}
        self._save_state()
        self._enter_gears(self.cfg['grab_push'])
    def cmd_unload(self):
        # after a cancel or an error: the P3 cuts the string off (no purge, no retraction)
        if self.gone and self.state == 'prepare':
            # the print stopped before it started and is not restarted: end the P3 job, then cut off
            self._end_job()
            self.state = 'unload_pending'
            self._msg('P3: unloading as soon as the P3 has stopped')
            return
        j = self._job()
        if j.get('state') == 'ending' or (self.state == 'cancelled' and j.get('state') in ('running', 'paused')):
            # the P3 finishes its current step first (after a cancel JOB_END is on its way: status not there yet)
            self.state = 'unload_pending'
            self._msg('P3: unloading as soon as the P3 has stopped')
            return
        if j.get('state') not in ('ended', 'aborted', 'error'):
            raise RuntimeError("SPLICER_UNLOAD: P3 job %s" % (j.get('state'),))
        # no retraction: the P3 cuts the string off, the rest stays in the printer (pulled out there)
        self.state = 'unload_wait'
        self.load = {'target': None, 'force': j.get('state') != 'ended'}
        self._msg('P3: cutting off')
    # ---- first start calibration
    def cmd_calibrate(self, a, b, load_out=None, material=None):
        # load_out: how far the P3 pushes the tip past its encoder before the user takes over (the screen wizard
        # asks for the tube length); material: of both inputs (splice settings of that pair)
        if self.state not in ('idle', 'done', 'error', 'cancelled'):
            raise RuntimeError("SPLICER_CALIBRATE: busy (%s)" % (self.state,))
        if a == b:
            raise RuntimeError("SPLICER_CALIBRATE: two different inputs")
        missing = self.cal_missing(link=False)
        if missing:
            raise RuntimeError(missing)
        self._reset()
        scale = self.store.get('scale') or 1.
        need = (self._job().get('capabilities') or {}).get('first_min')
        first = self.cfg['cal_first'] if not need else (need + self.cfg['cal_first_margin']) / scale
        self._p3('JOB_ADD_SEGMENTS SEGMENTS=%d:%.1f,%d:%.1f LAST=1' % (a, first, b, self.cfg['cal_second']))
        # END_OUT=0: no last cut, the scale step runs past the plan; the cut-off follows with a purge
        line = 'JOB_START LOAD_OUT=%.1f END_OUT=0 NAME=calibration HOTEND=%.1f SCALE=%.5f' % (
            load_out or self.cfg['cal_load_out'], self._hotend_guess(), scale)
        if material:
            m = ''.join(c for c in str(material) if c.isalnum())[:12] or 'PLA'
            line += ' MATERIALS=%d:%s,%d:%s' % (a, m, b, m)
        self._p3(line)
        self.state = 'cal_prepare'
        self.cal = {'a': a, 'b': b, 'fed': 0., 'path_cal_id': self._job().get('path_cal_id')}
        self._msg('P3 calibration: the P3 prepares a string with a colour change (input %d -> %d)' % (a, b))
    def cmd_extruder_cal(self, a, load_out=None, material=None):
        # the two lengths only, with one filament and no splice: the tip itself at the gears and at the nozzle.
        # The user saves or discards the result on the P3 screen; the scale stays as it is.
        if self.state not in ('idle', 'done', 'error', 'cancelled'):
            raise RuntimeError("extruder calibration: busy (%s)" % (self.state,))
        missing = self.cal_missing(link=False)
        if missing:
            raise RuntimeError(missing)
        self._reset()
        self._p3('JOB_ADD_SEGMENTS SEGMENTS=%d:%.1f LAST=1' % (a, self.cfg['cal_first'] + self.cfg['cal_second']))
        line = 'JOB_START LOAD_OUT=%.1f END_OUT=0 NAME=extruder_cal HOTEND=%.1f' % (
            load_out or self.cfg['cal_load_out'], self._hotend_guess())
        m = ''.join(c for c in str(material or '') if c.isalnum())[:12] or 'PLA'
        self._p3(line + ' MATERIALS=%d:%s' % (a, m))
        self.state = 'cal_prepare'
        self.cal = {'a': a, 'single': True, 'fed': 0., 'path_cal_id': self._job().get('path_cal_id')}
        self._msg('P3 extruder calibration: the P3 feeds input %d towards the extruder' % (a,))
    def _hotend_guess(self):
        # extruder -> nozzle to suggest on the screen: the stored or last measured one
        if self.calibrated():
            return self.store['path'] - self.store['to_extruder']
        return self.store.get('last_hotend') or self.cfg['cal_hotend']
    def _cal_result(self, save):
        if self.state != 'cal_confirm':
            raise RuntimeError('no calibration result to save')
        if save:
            self.store['to_extruder'], self.store['path'] = self.cal['result']
            self.store['path_cal_id'] = self.cal['path_cal_id']
            self._msg('P3 extruder calibration saved: encoder -> extruder %.1f mm, extruder -> nozzle %.1f mm'
                      % (self.store['to_extruder'], self.store['path'] - self.store['to_extruder']))
        else:
            self._msg('P3 extruder calibration discarded: the stored lengths stay')
        self._p3('JOB_CAL STATE=%s' % ('saved' if save else 'discarded',))
        self.state = 'cal_finish'
    def cmd_push(self, length):
        # the P3 pushes the tip further (length > 0) or back (< 0, only before the extruder holds it)
        if (self._job().get('step') or '') == 'unclamp':
            # cut-off without room: the tube is unclamped, the P3 pushes the cut piece out completely
            self._p3('JOB_PUSH_OUT')
            self._close_unclamp_prompt()
            return
        if self.state != 'cal_wait':
            raise RuntimeError("SPLICER_PUSH: only during SPLICER_CALIBRATE")
        if length < 0 and 'to_extruder' in self.cal:
            raise RuntimeError("SPLICER_PUSH: the extruder holds the filament, no retracting now")
        self._p3('JOB_FEED LENGTH=%.1f' % (length,))
        self.cal['moved_at'] = self.now
    def _settled(self, moved_at=None):
        # the P3 status the host holds was sent after the last move ended (encoder steady, link delay passed)
        if self.pr.get('busy') or self.idle_since is None or self.p3_time is None:
            return False
        if (self._job().get('step') or '') == 'push':
            return False
        if moved_at is None:
            moved_at = self.cal.get('moved_at', -1e9)
        return self.p3_time >= max(self.idle_since, moved_at) + self.cfg['settle']
    def _cal_do(self, what, fn):
        # encoder readings only from a settled status: otherwise run it from the tick once settled
        if not self.cal.get('defer') and self._settled():
            fn()
            return
        self.cal.setdefault('defer', []).append(fn)
        self._msg('P3 calibration: %s once the P3 reports a steady encoder' % (what,))
    def _tick_cal_wait(self, now):
        d = self.cal.get('defer')
        while d and self.state == 'cal_wait' and self._settled():
            try:
                d.pop(0)()
            except RuntimeError as e:
                self._msg('P3: %s' % (e,))
        if self.cal.get('auto') and not d and self.state == 'cal_wait' and self._settled():
            self._tick_to_color()
    # ---- calibration: by itself to just before the expected colour change
    def cmd_to_color(self, hotend, temp=None):
        if self.state != 'cal_wait':
            raise RuntimeError('only during the calibration')
        if self.cal.get('auto'):
            raise RuntimeError('the printer already extrudes by itself')
        if not self.cfg['cal_margin'] < hotend <= 3000.:
            raise RuntimeError('length extruder -> nozzle %.0f mm: more than %.0f mm needed'
                               % (hotend, self.cfg['cal_margin']))
        if temp:
            mn = self.pr.get('min_extrude') or 170.
            if not mn <= temp <= 300.:
                raise RuntimeError('nozzle %.0f C: outside %.0f ... 300 C' % (temp, mn))
            self._printer('M104 S%.0f' % (temp,))
        else:
            self._hot('extrude')
        def run():
            self._grip()
            self.cal['expect'] = self.cal['to_extruder'] + hotend
            self.cal['auto'] = {'e': 0., 'enc': self._job().get('encoder')}
            self._send_expect()
        self._cal_do('extruding to the expected colour change', run)
    def _send_expect(self):
        self._p3('JOB_CAL EXPECT=%.1f MARGIN=%.1f AUTO=%d'
                 % (self.cal['expect'], self.cfg['cal_margin'], 1 if self.cal.get('auto') else 0))
    def _stop_auto(self, msg=None):
        if self.cal.pop('auto', None) is not None:
            self._send_expect()
        if msg:
            self._msg(msg)
    def _tick_to_color(self):
        # short moves, each from a settled P3 encoder reading: the printer's E scale does not matter
        tgt, temp = self.pr.get('target'), self.pr.get('temp')
        if tgt is not None and (tgt < (self.pr.get('min_extrude') or 170.)
                                or (temp is not None and temp < tgt - self.cfg['hot_margin'])):
            return                          # still heating
        a, j = self.cal['auto'], self._job()
        enc = j.get('encoder')
        jc = 0. if self.cal.get('single') else (j.get('joint_c') or [None])[0]
        if enc is None or jc is None:
            return
        if a['e'] >= 20. and enc - a['enc'] < 0.5 * a['e']:
            self._stop_auto('!! P3 calibration: the extruder does not pull the filament (%.0f mm extruded, the P3'
                            ' encoder moved %.0f mm): go on by hand' % (a['e'], enc - a['enc']))
            return
        rest = self.cal['expect'] - (enc - jc) - self.cfg['cal_margin']
        if rest < 0.5:
            self._stop_auto('P3 calibration: %.0f mm before the expected %s, go on by hand'
                            % (rest + self.cfg['cal_margin'],
                               'nozzle' if self.cal.get('single') else 'colour change'))
            return
        step = min(rest, 25. if rest > 50. else 10.)
        a['e'] += step
        self._feed(step)
    def cmd_feed(self, length):
        # the printer's extruder feeds (length > 0) or retracts (< 0: back to the colour change after an overshoot;
        # the filament stays feed_keep mm in the gears)
        if self.state != 'cal_wait':
            raise RuntimeError("SPLICER_FEED: only during SPLICER_CALIBRATE")
        if self.cal.get('auto'):
            raise RuntimeError('wait: the printer still extrudes by itself')
        self._hot('SPLICER_FEED')
        if length < 0:
            self._check_back(self.cal['fed'] + sum(self.cal.get('pending_feed', [])), length)
        self.cal.setdefault('pending_feed', []).append(length)
        def run():
            self.cal['pending_feed'].remove(length)
            self._feed(length)
        self._cal_do('SPLICER_FEED', run)
    def _check_back(self, fed, length):
        if fed + length < self.cfg['feed_keep'] - 1e-6:
            raise RuntimeError("SPLICER_FEED: %.0f mm extruded so far, at most %.0f mm back (%.0f mm stay in the"
                               " extruder)" % (fed, max(0., fed - self.cfg['feed_keep']), self.cfg['feed_keep']))
    def _grip(self):
        if 'to_extruder' not in self.cal:
            enc = self._job().get('encoder')
            if enc is None:
                raise RuntimeError("SPLICER_FEED: no encoder position from the P3")
            self.cal['to_extruder'] = enc          # the tip sits at the extruder gears now
            self._p3('JOB_FEED GRIPPED=1')         # the P3 refuses retracting from now on
    def _feed(self, length):
        if length < 0 and 'to_extruder' not in self.cal:
            raise RuntimeError("SPLICER_FEED: nothing extruded yet")
        self._grip()
        self._printer('SAVE_GCODE_STATE NAME=P3_HOST')
        self._printer('M83')
        self._printer('G1 E%.2f F%d' % (length, 300))
        self._printer('RESTORE_GCODE_STATE NAME=P3_HOST')
        self.cal['fed'] += length
        self.cal['moved_at'] = self.now
    def cmd_color_seen(self):
        if self.state != 'cal_wait' or ('to_extruder' not in self.cal and not self.cal.get('defer')):
            raise RuntimeError("SPLICER_COLOR_SEEN: feed with SPLICER_FEED first")
        self._stop_auto()                          # seen earlier than expected: no further move
        self._cal_do('SPLICER_COLOR_SEEN', self._color_seen)
    def _color_seen(self):
        if 'to_extruder' not in self.cal:
            raise RuntimeError("SPLICER_COLOR_SEEN: feed with SPLICER_FEED first")
        j = self._job()
        if self.cal.get('single'):
            path = j.get('encoder')
            if path is None:
                raise RuntimeError("no encoder position from the P3")
            if path <= self.cal['to_extruder']:
                raise RuntimeError("nozzle %.0f mm not past the extruder %.0f mm" % (path, self.cal['to_extruder']))
            self.cal['result'] = (round(self.cal['to_extruder'], 1), round(path, 1))
            self.cal['hotend'] = path - self.cal['to_extruder']
            line = 'JOB_CAL TO_EXTRUDER=%.1f PATH=%.1f' % self.cal['result']
            if self.calibrated():
                line += ' OLD_TO_EXTRUDER=%.1f OLD_PATH=%.1f' % (self.store['to_extruder'], self.store['path'])
            self._p3(line)
            self.state = 'cal_confirm'
            return
        jc = (j.get('joint_c') or [None])[0]
        if jc is None or j.get('encoder') is None:
            raise RuntimeError("SPLICER_COLOR_SEEN: no joint / encoder from the P3")
        path = j['encoder'] - jc
        if path <= self.cal['to_extruder']:
            raise RuntimeError("SPLICER_COLOR_SEEN: nozzle %.0f mm not past the extruder %.0f mm"
                               % (path, self.cal['to_extruder']))
        self.store['path'] = round(path, 1)
        self.cal['hotend'] = path - self.cal['to_extruder']
        self.store['to_extruder'] = round(self.cal['to_extruder'], 1)
        self.store['path_cal_id'] = self.cal['path_cal_id']
        if self.cal.get('expect') and abs(path - self.cal['expect']) > self.cfg['cal_margin']:
            self._msg('P3 calibration: the colour change came %+.0f mm from the expected point (length extruder ->'
                      ' nozzle %.0f mm): check that length if it is not right' % (
                          path - self.cal['expect'], path - self.cal['to_extruder']))
        self._p3('JOB_LOADED PATH=%.2f' % (path,))
        self._p3('JOB_CAL SCALE_MAX=%.0f SCALE_SPAN=%.0f SCALE_REFS=%d TUBE=%.1f HOTEND=%.1f' % (
            self.cfg['cal_scale_max'], self.cfg['cal_scale_span'], self.cfg['cal_scale_refs'],
            self.store['to_extruder'], self.store['path'] - self.store['to_extruder']))
        self.cal['e0'] = self.pr.get('live_e', 0.)
        self.cal['e'] = 0.
        self.last_sync = -1e9
        self._save_state()
        self.state = 'cal_scale'
        self._msg('P3 calibration: encoder -> extruder %.1f mm, encoder -> nozzle %.1f mm (saved); measuring the'
                  ' scale (the printer extrudes up to %.0f mm)' % (self.store['to_extruder'], self.store['path'],
                                                                   self.cfg['cal_scale_max']))
    def _tick_cal_scale(self, now):
        j = self._job()
        self.sync_base = self.cal['e0']
        if now - self.last_sync >= self.cfg['sync_every']:
            self.last_sync = now
            self._sync()
        self._answer_refs(now)
        cal = j.get('calibration') or {}
        fit = j.get('fit')
        used = [r[0] for r in (j.get('ref_events') or []) if r[2]]
        span = (max(used) - min(used)) if used else 0.
        done = (cal.get('count', 0) >= self.cfg['cal_scale_refs'] and fit and fit.get('n', 0) >= self.cfg['cal_scale_refs']
                and span >= self.cfg['cal_scale_span'] and not (j.get('warnings') or {}).get('scale'))
        if self.pr.get('busy'):
            return
        if not done and self.cal['e'] < self.cfg['cal_scale_max']:
            step = self.cfg['cal_scale_step']
            self._printer('G1 E%.2f F%d' % (step, round(60. * self.cfg['cal_scale_speed'])))
            self.cal['e'] += step
            return
        self._sync()
        self.sync_base = None
        if done:
            self.store['scale'] = round(float(j.get('scale')), 5)
            self._msg('P3 calibration: scale %.5f (string mm per printer mm) from %d buffer references, residual %.2f mm'
                      % (self.store['scale'], fit['n'], fit.get('residual', 0.)))
        else:
            self._msg('P3 calibration: scale not measured (%d buffer references in %.0f mm)'
                      % (cal.get('count', 0), self.cal['e']))
        self._restore_state()
        self.state = 'cal_finish'
        self._msg('P3 calibration: cutting off')
    # ---- ticking
    def _save_state(self):
        # the host's own extruder moves run relative; the print file's modes stay as they were
        self._printer('SAVE_GCODE_STATE NAME=P3_HOST')
        self._printer('M83')
    def _restore_state(self):
        self._printer('RESTORE_GCODE_STATE NAME=P3_HOST')
    def _pause(self, reason):
        if not self.paused_by_p3:
            self.paused_by_p3 = True
            self.paused_reason = reason
            self._printer(self.cfg['pause_cmd'])
            self._msg('P3: printer paused: ' + reason)
    def _feed_stall(self, fs):
        if self.paused_by_p3 and not self.paused_reason.startswith('P3 feed'):
            self.paused_by_p3 = False                    # (an own pause before: this one needs the user)
        self.feed_paused = bool(self.pr.get('paused'))
        self._pause('P3 feed check: the filament is not feeding')
        why = ('At E %.0f the printer took %.0f mm of filament, but the filament at the P3 moved only %.0f mm. The'
               ' extruder is probably slipping on a bad splice, or the filament is stuck. Check the extruder and the'
               ' filament path, push or pull the filament through if needed, then resume the print.'
               % (fs.get('e') or 0., fs.get('printer') or 0., fs.get('moved') or 0.))
        self._error('P3 feed check: ' + why)
        r = lambda m: self._printer('RESPOND TYPE=command MSG="action:%s"' % (m,))
        r('prompt_end')
        r('prompt_begin P3: filament not feeding')
        r('prompt_text ' + why)
        r('prompt_footer_button Close|RESPOND TYPE=command MSG=action:prompt_end|secondary')
        r('prompt_footer_button Resume|RESUME|primary')
        r('prompt_show')
    # ---- filament exchange
    def _tick_swap(self, j, now):
        # True: the exchange holds the printer (nothing else to do this tick)
        sw, done = j.get('swap'), j.get('swap_done') or 0
        s = self.swap
        if sw and sw.get('n', 0) > self.swap_seen and (s is None or s['n'] != sw['n']):
            self.swap_seen = sw['n']
            prev = s
            s = self.swap = {'n': sw['n'], 'input': sw['input'], 'paused': False, 'cooling': False, 'target': None,
                             'fan': None, 'shown': None, 'pause_seen': False}
            if prev is not None and prev['paused']:
                # the next exchange before this one has resumed (another input ran out): still paused at standby,
                # the print temperature and fan of the first one are restored at the end
                s.update((k, prev[k]) for k in ('paused', 'cooling', 'target', 'fan', 'pause_seen'))
                if prev.get('reheat'):
                    # (the first one heated back already: the standby again until this one's filament is in)
                    self._printer('M104 S%.0f' % (min(self.cfg['swap_standby_temp'], prev['target'] or 1e9),))
            why = {'runout': 'input %d ran out', 'manual': 'input %d: exchange asked on the P3',
                   'missing': 'input %d has no filament'}.get(sw.get('reason'), 'input %d') % (sw['input'],)
            self._msg('P3: filament exchange: ' + why)
        if s is None:
            return False
        if sw and sw.get('n') == s['n']:
            if s.get('prep'):
                s['prep'] = False               # (began in the preparation, the print runs now: paused as usual)
                s['shown'] = None
            stage = sw.get('stage')
            # (start / room / splice_first: the P3 still needs the printer to use filament: it prints on)
            if not s['paused'] and stage not in ('start', 'room', 'splice_first'):
                if self.cfg['swap_mode'] == 'slow' and sw.get('cut') and not self.pr.get('paused'):
                    usable = j.get('usable_level')
                    if not s.get('slow'):
                        s['slow'] = True
                        self.swap_factor = self.cfg['swap_speed']
                        self._msg('P3: input %d ran out: the print goes on at %d %% until the new filament is'
                                  ' spliced on (insert it, it loads by itself)'
                                  % (s['input'], round(100. * self.cfg['swap_speed'])))
                    elif j.get('starved') or j.get('rate_pause') or (
                            usable is not None and usable <= self.cfg['swap_reserve']):
                        self.swap_factor = None
                        self._swap_pause(s)
                        self._msg('P3: the buffer is nearly empty before the new filament is spliced on: paused')
                else:
                    self._swap_pause(s)
            if s['paused']:
                temp = self.pr.get('temp')
                if s['cooling'] and temp is not None and temp <= self.cfg['swap_standby_temp'] + self.cfg['swap_standby_margin']:
                    s['cooling'] = False
                    self._swap_fan(s['fan'])
                if stage in ('load', 'splice') and not s.get('reheat') and s['target'] \
                        and s['target'] > self.cfg['swap_standby_temp']:
                    # the new filament is in: the nozzle heats back while the P3 loads and splices (from the standby
                    # that took ~100 s after the splice, P3 2026-12-24: looked like the print would not go on)
                    s['reheat'] = True
                    if s['cooling']:
                        s['cooling'] = False
                        self._swap_fan(s['fan'])
                    self._printer('M104 S%.0f' % (s['target'],))
                    self._msg('P3: new filament on input %d: the nozzle heats back to %.0f C meanwhile'
                              % (s['input'], s['target']))
                if self.pr.get('paused'):
                    s['pause_seen'] = True
                elif s['pause_seen']:
                    # resumed by hand while the P3 is not ready: it cannot feed, pause again
                    s['pause_seen'] = False
                    self._printer(self.cfg['pause_cmd'])
                    self._error('P3: the filament exchange is not finished: printer paused again')
            if (self.cfg['swap_match'] and sw.get('reason') == 'runout' and stage in ('eject_wait', 'load_wait')
                    and not s.get('matched')):
                s['matched'] = True
                m = self._swap_match(sw['input'], j)
                if m is not None:
                    self._msg('P3: input %d ran out: input %d has the same filament (%s %s), it goes on with that'
                              % (sw['input'], m, self.plan['colours'].get(m), self.plan['materials'].get(m, '')))
                    self._p3('JOB_SWAP INPUT=%d ACTION=use' % (m,))
                    s['use'] = m
            key = (stage, sw.get('message'), sw.get('input'), tuple(sw.get('choices') or ()))
            if key != s['shown']:
                s['shown'] = key
                self._swap_dialog(sw, s)
            return s['paused']
        # the P3 does not show it any more: finished, or gone with the job
        self.swap = None
        if self.swap_factor is not None:
            self.swap_factor = None
            if not s['paused']:
                self._msg('P3: input %d spliced on: full speed again' % (s.get('use') or s['input'],))
        self._printer('RESPOND TYPE=command MSG="action:prompt_end"')
        if s['cooling']:
            self._swap_fan(s['fan'])
        if s['paused'] and self.cfg['swap_idle_timeout'] > 0.:
            self._printer('SET_IDLE_TIMEOUT TIMEOUT=%d' % (round(self.pr.get('idle_timeout') or 600.),))
        if done >= s['n']:
            if s['paused']:
                t = s['target']
                if t:
                    temp = self.pr.get('temp')
                    if temp is not None and temp < t - 2.:
                        self._msg('P3: input %d exchanged: waiting for the nozzle (%.0f -> %.0f C), then the print'
                                  ' resumes by itself' % (s['input'], temp, t))
                    self._printer('M109 S%.0f' % (t,))
                self._msg('P3: input %d exchanged: resuming' % (s['input'],))
                self.paused_by_p3 = True
                self._resume()
            else:
                self._msg('P3: input %d exchanged' % (s['input'],))
            return True
        self._msg('P3: filament exchange of input %d ended with the job' % (s['input'],))
        return False
    def _same_filament(self, plan, i):
        # the other inputs with the colour and material of input i in the print file's slots
        cols, mats = plan.get('colours') or {}, plan.get('materials') or {}
        c, m = cols.get(i), (mats.get(i) or '').upper()
        if not c:
            return []
        n = int(self.cfg['inputs'])
        act = self._job().get('active')
        return [k for k in sorted(cols) if k != i and cols[k] == c and (mats.get(k) or '').upper() == m
                and k <= n and not (act and k > act)]
    def _spare_groups(self, plan):
        # {input the print uses: [inputs of its filament with filament at their switch]}, [those without filament]
        present = self._job().get('present')
        groups, empty = {}, []
        for i in sorted(set(s[0] for s in plan['segments'])):
            same = self._same_filament(plan, i)
            have = [k for k in same if present is None or k in present]
            empty += [k for k in same if k not in have and k not in empty]
            if have:
                groups[i] = have
        return groups, empty
    def _match_ask(self, groups, empty):
        # the print start waits (paused in SPLICER_PRINT_START): Acknowledge / Abort, here and on the P3 screen
        plan = self.plan
        cols, mats = plan.get('colours') or {}, plan.get('materials') or {}
        rows = ['input %d (%s %s) -> input %s' % (i, cols.get(i), mats.get(i, ''), ', '.join(str(k) for k in v))
                for i, v in sorted(groups.items())]
        r = lambda m: self._printer('RESPOND TYPE=command MSG="action:%s"' % (m,))
        r('prompt_begin P3: automatic filament exchange is on')
        r('prompt_text If an input runs out, the print goes on with another input of the same filament:')
        for row in rows:
            r('prompt_text %s' % (row,))
        if empty:
            r('prompt_text (same filament, but no filament at the switch, not used: input %s)'
              % (', '.join(str(k) for k in empty),))
        r('prompt_text Acknowledge: the P3 loads these inputs while it prepares. Abort: the print is cancelled.')
        r('prompt_footer_button Acknowledge|SPLICER_SWAP ACTION=match_ok|primary')
        r('prompt_footer_button Abort|SPLICER_SWAP ACTION=match_abort|error')
        r('prompt_show')
        code = ','.join('%d-%s-%s-%s' % (i, (cols.get(i) or '#').lstrip('#'), (mats.get(i) or '-').replace(' ', '_'),
                                         '.'.join(str(k) for k in v)) for i, v in sorted(groups.items()))
        self._p3('JOB_MATCH_ASK MATCH=%s%s' % (code, ' EMPTY=%s' % ('.'.join(str(k) for k in empty),) if empty else ''))
        self._msg('P3: automatic filament exchange is on: %s. Acknowledge or abort (here or on the P3 screen)'
                  % ('; '.join(rows),))
    def _match_answer(self, ok):
        if self.state != 'match_ask':
            raise RuntimeError('SPLICER_SWAP: no automatic exchange question is open')
        self._printer('RESPOND TYPE=command MSG="action:prompt_end"')
        self._p3('JOB_MATCH_ASK CLEAR=1')
        path, now = self.match_pending
        self.match_pending = None
        if ok:
            self._msg('P3: automatic filament exchange acknowledged: the P3 loads input %s while it prepares'
                      % (', '.join(str(k) for k in sorted(set(k for v in self.spares.values() for k in v))),))
            self._begin_job(path, now)
            return 'acknowledged'
        self.spares = {}
        self.state = 'idle'
        self._msg('P3: automatic filament exchange not acknowledged: the print is cancelled')
        self._printer(self.cfg['cancel_cmd'])
        return 'aborted: print cancelled'
    def _swap_match(self, i, j):
        # an acknowledged stand-in for input i with filament at its switch (P3 status 'present'; an older P3
        # without it: the P3 refuses an empty one itself)
        present = j.get('present')
        for k in self.spares.get(i) or []:
            if present is None or k in present:
                return k
        return None
    def _drop_swap(self):
        # the print stopped during an exchange: its dialog goes (its buttons would ask a P3 that no longer
        # exchanges), the fan back if it still cooled to the standby
        s, self.swap = self.swap, None
        self.swap_factor = None
        if s is None:
            return
        self._printer('RESPOND TYPE=command MSG="action:prompt_end"')
        if s['cooling']:
            self._swap_fan(s['fan'])
        self._msg('P3: filament exchange of input %d ended with the print' % (s['input'],))
    def _tick_swap_prep(self, j):
        # an exchange in the preparation (the printer waits in SPLICER_PRINT_START or loads): only the dialog, no
        # pause, no standby, no resume. True while one runs
        sw, s = j.get('swap'), self.swap
        if sw and sw.get('prep'):
            if s is None or s['n'] != sw['n']:
                self.swap_seen = max(self.swap_seen, sw['n'])
                s = self.swap = {'n': sw['n'], 'input': sw['input'], 'paused': False, 'cooling': False, 'target': None,
                                 'fan': None, 'shown': None, 'pause_seen': False, 'prep': True}
                why = {'runout': 'input %d ran out', 'missing': 'input %d has no filament'}.get(
                    sw.get('reason'), 'input %d') % (sw['input'],)
                self._msg('P3: filament exchange during the preparation: ' + why)
            key = (sw.get('stage'), sw.get('message'), sw.get('input'), tuple(sw.get('choices') or ()),
                   bool(sw.get('wait_grip')))
            if key != s['shown']:
                s['shown'] = key
                self._swap_dialog(sw, s)
            return True
        if s is not None and s.get('prep'):
            self.swap = None
            self._printer('RESPOND TYPE=command MSG="action:prompt_end"')
            if (j.get('swap_done') or 0) >= s['n']:
                self._msg('P3: input %d exchanged, the preparation goes on' % (s['input'],))
            else:
                self._msg('P3: filament exchange of input %d ended with the job' % (s['input'],))
        return False
    def _swap_pause(self, s):
        s['paused'] = True
        s['target'] = self.pr.get('target')
        s['fan'] = self.pr.get('fan')
        if not self.paused_by_p3 and not self.pr.get('paused'):
            self._printer(self.cfg['pause_cmd'])
        self.paused_by_p3 = True
        self.paused_reason = 'P3 filament exchange'
        standby = self.cfg['swap_standby_temp']
        if s['target'] is not None and s['target'] > standby:
            self._printer('M104 S%.0f' % (standby,))
        if self.cfg['swap_idle_timeout'] > 0.:
            self._printer('SET_IDLE_TIMEOUT TIMEOUT=%d' % (round(self.cfg['swap_idle_timeout']),))
        if self.pr.get('temp') is not None and self.pr['temp'] > standby + self.cfg['swap_standby_margin']:
            s['cooling'] = True
            self._printer('M106 S%d' % (round(255. * max(0., min(1., self.cfg['swap_fan_speed']))),))
        self._msg('P3: printer paused for the filament exchange (nozzle %.0f C -> standby %.0f C)'
                  % (s['target'] or 0., min(standby, s['target'] or standby)))
    def _swap_fan(self, speed):
        self._printer('M106 S%d' % (round(255. * max(0., min(1., speed or 0.))),) if speed else 'M107')
    def _swap_dialog(self, sw, s):
        n = sw['input']
        stage = sw.get('stage')
        r = lambda m: self._printer('RESPOND TYPE=command MSG="action:%s"' % (m,))
        txt = ''.join(c for c in (sw.get('message') or stage or '') if c not in '"#;*\n|')
        r('prompt_end')
        r('prompt_begin P3: filament exchange (input %d)' % (n,))
        r('prompt_text ' + txt)
        if s.get('prep'):
            r('prompt_text The print has not started: the printer waits for the P3. %sButtons here or input %d on the P3'
              ' screen.' % ('The P3 goes on once the extruder holds the filament. ' if sw.get('wait_grip') else '', n))
        elif s['paused']:
            r('prompt_text The print is paused, the nozzle waits at %.0f C. Buttons here or input %d on the P3 screen.'
              % (min(self.cfg['swap_standby_temp'], s['target'] or 1e9), n))
        else:
            r('prompt_text The print goes on until the P3 has cut, then it pauses.')
        if stage == 'eject_wait':
            r('prompt_button Eject the rest|SPLICER_SWAP INPUT=%d ACTION=eject|primary' % (n,))
        elif stage == 'eject_failed':
            r('prompt_button Try again|SPLICER_SWAP INPUT=%d ACTION=eject|primary' % (n,))
            r('prompt_button Taken out by hand|SPLICER_SWAP INPUT=%d ACTION=skip|secondary' % (n,))
        elif stage == 'load_wait':
            r('prompt_button Load the new filament|SPLICER_SWAP INPUT=%d ACTION=load|primary' % (n,))
        if stage in ('eject_wait', 'eject_failed', 'load_wait') and sw.get('choices'):
            # another input's filament takes input n's pieces from now on (or that input's number on the P3)
            r('prompt_text Or use the filament of another input from now on:')
            r('prompt_button_group_start')
            for k in sw['choices']:
                r('prompt_button Use input %d|SPLICER_SWAP INPUT=%d ACTION=use|info' % (k, k))
            r('prompt_button_group_end')
        r('prompt_footer_button Close|RESPOND TYPE=command MSG=action:prompt_end|secondary')
        r('prompt_footer_button Cancel print|%s|error' % (self.cfg['cancel_cmd'],))
        r('prompt_show')
    def cmd_swap(self, inp=0, action=''):
        # SPLICER_SWAP [INPUT=n] [ACTION=eject|skip|load|use]: without ACTION an exchange of INPUT starts; use: INPUT
        # takes the pieces of the input being exchanged from now on. ACTION=match_ok|match_abort: the print start's
        # swap_match question
        if action in ('match_ok', 'match_abort'):
            return self._match_answer(action == 'match_ok')
        sw = self._job().get('swap')
        if not inp:
            if not sw:
                raise RuntimeError('SPLICER_SWAP: INPUT= needed (no exchange runs)')
            inp = sw['input']
        if action:
            self._p3('JOB_SWAP INPUT=%d ACTION=%s' % (int(inp), action))
        else:
            if self.state != 'printing':
                raise RuntimeError('SPLICER_SWAP: no print running (%s)' % (self.state,))
            self._p3('JOB_SWAP INPUT=%d' % (int(inp),))
    def _resume(self):
        if self.paused_by_p3:
            self.paused_by_p3 = False
            self.paused_reason = ''
            self._printer(self.cfg['resume_cmd'])
            self._msg('P3: resumed')
    def _start_printing(self):
        self.e0 = self.pr.get('cmd_e', 0.)
        self.state = 'printing'
        self.last_sync = -1e9
        self.user_factor = self.pr.get('speed_factor', 1.) or 1.
        self._printer(self.cfg['resume_cmd'])
        self._msg('P3: loaded, printing')
    def tick(self, now):
        self.now = now
        if self.pr.get('busy'):
            self.idle_since = None
        elif self.idle_since is None:
            self.idle_since = now
        j = self._job()
        jst = j.get('state')
        if self.p3_time is not None:
            self._unclamp_check()
        active = self.state not in ('idle', 'done', 'error', 'cancelled')
        # link
        if active and (self.p3_time is None or now - self.p3_time > self.cfg['p3_timeout']):
            if not self.lost:
                self.lost = True
                if self.state == 'printing':
                    self._pause('no status from the P3')
            return
        if self.lost and self.p3_time is not None and now - self.p3_time <= self.cfg['p3_timeout']:
            self.lost = False
            if self.paused_reason == 'no status from the P3':
                self._msg('P3: link back')
        if active and jst in ('error', 'aborted') and self.state not in ('unload_wait', 'cancelled', 'unload_pending'):
            self.error = j.get('error') or jst
            self._close_load_prompt()
            # the P3 job is gone: stopped by the user (STOP on the P3 screen, an input button, JOB_ABORT), failed
            # before the print ran, or a P3 error while printing -> cancel the print (on_p3_error: pause keeps a
            # print with a P3 error paused instead)
            if jst == 'aborted' or self.state != 'printing' or self.cfg['on_p3_error'] != 'pause':
                self._error('P3 %s: %s: print cancelled' % (jst, self.error))
                self.paused_by_p3 = False
                self.paused_reason = ''
                self._printer(self.cfg['cancel_cmd'])
            else:
                self._pause('P3 %s: %s' % (jst, self.error))
            self.state = 'error'
            return
        if self.state == 'prepare':
            if (not self.gone and self.pr.get('printing') is False and self.start_t is not None
                    and now - self.start_t > self.cfg['start_grace']):
                self.gone = True                    # the change to 'cancelled' was not seen
            if self.gone:
                if not self.gone_prompt:
                    self.gone_prompt = True
                    self._gone_dialog()
                self._requests(j)
                self._host_info(now)
                return
        self._requests(j)
        self._host_info(now)
        getattr(self, '_tick_' + self.state, lambda now: None)(now)
    def _host_info(self, now):
        temp, tgt = self.pr.get('temp'), self.pr.get('target')
        if temp is None or tgt is None:
            return
        heat = self.file_temp or 0.
        ask = 2 if self.state == 'load_failed' else 1 if self.cold_prompt else 0
        info = (round(temp), round(tgt), bool(self.pr.get('printing')), ask, round(heat))
        last = getattr(self, 'host_sent', (None, -1e9))
        if (info != last[0] and (now - last[1] >= 2. or info[3] != (last[0] or (0,) * 5)[3])) or now - last[1] >= 10.:
            self.host_sent = (info, now)
            # ASK=1: the P3 screen asks to heat the nozzle (to HEAT, the print file's temperature) for loading;
            # ASK=2: the extruder did not take the filament: the P3 screen offers to try again
            self._p3('JOB_HOST NOZZLE=%.0f TARGET=%.0f MIN=%.0f PRINTING=%d HEAT=%.0f ASK=%d OFFSET=%.1f'
                     % (temp, tgt, self.pr.get('min_extrude') or 170., 1 if info[2] else 0, heat,
                        ask, float(self.cfg['splice_offset'])))
    # loading wizard on the P3 screen: its extrude / colour seen / loaded buttons come as requests in the P3
    # status; each is handled once and answered (JOB_REQUEST_DONE, the answer is shown on the screen)
    def _requests(self, j):
        reqs = j.get('requests') or []
        sess = j.get('request_session')
        if sess != self.req_session:
            # ids count up per P3 session: the ones still listed when this host (re)starts are new to it
            self.req_session, self.req_last = sess, 0
        for rid, action, params in reqs:
            if rid <= self.req_last:
                continue
            self.req_last = rid
            if not isinstance(params, dict):            # older P3 side: [id, action, length]
                params = {'length': params}
            try:
                msg = self._request(action, params)
            except RuntimeError as e:
                msg = str(e)
            msg = ''.join(c for c in msg if c not in '"#;*\n')[:80]
            self._p3('JOB_REQUEST_DONE ID=%d MSG="%s"' % (rid, msg))
    def _request(self, action, params):
        length = float(params.get('length') or 0.)
        printing = self.pr.get('printing')
        if action in ('match_ok', 'match_abort'):
            return self._match_answer(action == 'match_ok')
        if action == 'heat':
            t = float(params.get('temp') or 0.)
            mn = self.pr.get('min_extrude') or 170.
            if not mn <= t <= 300.:
                raise RuntimeError('nozzle %.0f C: outside %.0f ... 300 C' % (t, mn))
            self._printer('M104 S%.0f' % (t,))
            return 'nozzle heating to %.0f C' % (t,)
        if action == 'cool':
            if printing:
                raise RuntimeError('the printer prints: the nozzle stays on')
            self._printer('M104 S0')
            return 'nozzle off'
        if action == 'calibrate':
            if printing:
                raise RuntimeError('the printer prints: no calibration now')
            self.cmd_calibrate(int(params['a']), int(params['b']), load_out=params.get('load_out'),
                               material=params.get('material'))
            return 'calibration started: the P3 prepares the colour change'
        if action == 'extruder_cal':
            if printing:
                raise RuntimeError('the printer prints: no calibration now')
            self.cmd_extruder_cal(int(params['a']), load_out=params.get('load_out'), material=params.get('material'))
            return 'calibration started: the P3 feeds the filament'
        if action == 'to_color':
            self.cmd_to_color(float(params.get('hotend') or 0.), params.get('temp'))
            return 'heats, then extrudes by itself'
        if action in ('cal_save', 'cal_discard'):
            self._cal_result(action == 'cal_save')
            return 'saved: cutting off' if action == 'cal_save' else 'discarded: cutting off'
        if action == 'grab_test':
            # +-1 mm on the extruder to see on the P3 encoder whether the gears hold the filament; with a cold
            # nozzle as a stepper move (FORCE_MOVE, [force_move] in p3_host.cfg): the tip is only in the gears
            if abs(length) > 2.:
                raise RuntimeError('grab test: at most 2 mm')
            if self.state != 'cal_wait':
                raise RuntimeError('grab test only during a calibration (%s)' % (self.state,))
            tgt, temp = self.pr.get('target'), self.pr.get('temp')
            mn = self.pr.get('min_extrude') or 170.
            if temp is not None and temp >= mn and tgt is not None and tgt >= mn:
                self._printer('SAVE_GCODE_STATE NAME=P3_HOST')
                self._printer('M83')
                self.out_printer.append('G1 E%.2f F%d' % (length, 120))
                self._printer('RESTORE_GCODE_STATE NAME=P3_HOST')
            else:
                self._printer('FORCE_MOVE STEPPER=extruder DISTANCE=%.2f VELOCITY=2' % (length,))
            return 'extruder %+.0f mm' % (length,)
        if action == 'extrude' and self.state in ('idle', 'done', 'error', 'cancelled'):
            # manual purge before a calibration (no job): the printer must not be printing
            if printing:
                raise RuntimeError('the printer prints: no extruding from the P3 screen')
            self._hot('extrude')
            self._printer('SAVE_GCODE_STATE NAME=P3_HOST')
            self._printer('M83')
            self._printer('G1 E%.2f F%d' % (length, 300))
            self._printer('RESTORE_GCODE_STATE NAME=P3_HOST')
            return '%s %.0f mm%s' % ('extruding' if length > 0 else 'retracting', abs(length), self._heating_note())
        if action == 'extrude':
            if self.state == 'cal_wait':
                self.cmd_feed(length)
                return '%s %.0f mm%s (fed %.0f)' % ('extruding' if length > 0 else 'retracting', abs(length),
                                                    self._heating_note(),
                                                    self.cal['fed'] + sum(self.cal.get('pending_feed', [])))
            raise RuntimeError('the printer loads by itself now (%s)' % (self.state,))
        if action == 'color_seen':
            self.cmd_color_seen()
            if self.state == 'cal_confirm':
                return 'measured'
            if self.state == 'cal_scale':
                return 'colour change saved: measuring the scale'
            return 'colour change: saved once the encoder is steady' if not self.cal.get('single') \
                else 'measured once the encoder is steady'
        if action == 'load_retry':
            self.cmd_load_retry()
            return 'the extruder takes the filament again'
        raise RuntimeError('unknown request %s' % (action,))
    def _tick_prepare(self, now):
        j = self._job()
        if self._tick_swap_prep(j) and not ((j.get('swap') or {}).get('wait_grip') and j.get('state') == 'loading'):
            # (an exchange that waits for the extruder's grip: the loading goes on)
            self.load_ready = None
            return
        if self._job().get('state') != 'loading':
            return
        tgt = self.pr.get('target')
        mn = self.pr.get('min_extrude') or 170.
        if tgt is not None and tgt < mn:
            # the P3 is ready to load but the nozzle is not hot (SPLICER_PRINT_START before the heating in the start
            # G-code, or the heaters were switched off): asked on the printer and on the P3 screen (JOB_HOST ASK=1);
            # loading waits
            if not self.cold_prompt:
                self.cold_prompt = True
                self._msg('P3: the P3 is ready to load, the nozzle has to be hot (target %.0f C, extruding needs'
                          ' %.0f C): heat it up (here or on the P3 screen) or cancel the print' % (tgt, mn))
                self._cold_dialog(tgt, mn)
            return
        if self.cold_prompt:
            self.cold_prompt = False
            self._printer('RESPOND TYPE=command MSG="action:prompt_end"')
        if self._hot_wait():
            self.load_ready = None
            return                                       # (extruder and P3 start together: only once it is hot)
        if self.load_ready is None:
            self.load_ready = now
        if now - self.load_ready < 1.:
            return                                       # the P3's push has just ended: encoder not steady yet
        self.load_ready = None
        self.state = 'loading'
        self.load = {'retries': 0, 'cmd': None}
        self._save_state()
        self._msg('P3: loading: the tip is %.0f mm before the extruder gears, the extruder takes it in slowly'
                  % (self.store['to_extruder'] - (self._job().get('encoder') or 0.),))
        self._enter_gears()
    def _enter_gears(self, more=0.):
        # the extruder turns while the P3 pushes the tip into the gears, both slowly; the extruder goes on after the
        # P3's push: only then the encoder tells whether the gears hold the filament (_tick_loading). more: another
        # try, the P3 up to this much further
        ld, v = self.load, self.cfg['grab_speed']
        j = self._job()
        enc = j.get('encoder') or 0.
        push = self.store['to_extruder'] + self.cfg['load_into_gears'] - enc
        push = min(self.cfg['load_before_gears'] + self.cfg['load_into_gears'] + 10., max(more, push, 0.))
        lv, full = j.get('buffer_level'), j.get('buffer_max')
        if more and lv is not None and full is not None:
            push = min(push, max(0., full + self.cfg['grab_over'] - lv))
        if push >= 0.5:
            self._p3('JOB_FEED LENGTH=%.1f SPEED=%.1f' % (push, v))
        else:
            push = 0.
        scale = min(1.2, max(0.8, self.store.get('scale') or 1.))
        e = (push + self.cfg['grab_check']) / scale
        ld.update({'phase': 'gears', 'reach': enc + push, 'cmd': self.pr.get('cmd_e', 0.) + e, 'moved_at': self.now,
                   'sent': self.now})
        self._printer('G1 E%.3f F%d' % (e, round(60. * v / scale)))
    def _margin(self, rate):
        # s the printer can go on at `rate` before the buffer runs out. While the P3 splices its drive stands:
        # the buffer must last the splice. Otherwise it refills at its feed speed: no limit unless the printer
        # pulls faster than that.
        j = self._job()
        usable = j.get('usable_level')
        if usable is None:
            return 1e9
        busy = j.get('busy_s') or 0.
        if busy > 0. or j.get('splicing'):
            return usable / max(rate, 0.1) - busy
        feed = (j.get('capabilities') or {}).get('feed_speed') or 0.
        if rate < 0.9 * feed:
            return 1e9
        return usable / max(rate - 0.9 * feed, 0.1)
    def _tick_loading(self, now):
        j = self._job()
        if self._tick_swap_prep(j):
            # (an exchange from the load position waits for the grip: the gear entry goes on)
            sw = j.get('swap') or {}
            if self.load.get('phase') != 'gears' and sw.get('stage') not in ('start', 'room', 'splice_first'):
                return                                   # the P3 cuts / waits for the user: the extruder stands
        ld = self.load
        cmd_e = self.pr.get('cmd_e', 0.)
        live_e = self.pr.get('live_e', 0.)
        if ld['cmd'] is not None and live_e < ld['cmd'] - 0.05:
            return                                       # previous load move still running
        enc = self._job().get('encoder') or 0.
        if ld['phase'] == 'gears':
            # (the encoder after the move; the P3's push must have arrived and ended)
            if not self._settled(ld['moved_at']) or abs(self._job().get('push_pending') or 0.) > 0.05:
                return
            past = enc - ld['reach']                     # beyond what the P3's push alone can reach
            if past < self.cfg['grab_min'] * self.cfg['grab_check']:
                if ld['retries'] < self.cfg['grab_retries']:
                    ld['retries'] += 1
                    self._msg('P3: the extruder did not take the filament (encoder %.0f mm, expected %.0f): try %d'
                              % (enc, ld['reach'] + self.cfg['grab_check'], ld['retries'] + 1))
                    self._enter_gears(self.cfg['grab_push'])
                    return
                self._restore_state()
                self.state = 'load_failed'
                self._load_dialog('encoder %.0f mm, the gears are at %.0f' % (enc, self.store['to_extruder']))
                return
            ld['phase'] = 'gripped'
            self._p3('JOB_FEED GRIPPED=1')               # the P3 keeps the buffer full from now on
            self._msg('P3: the extruder holds the filament (tip %.0f mm past the gears)'
                      % (enc - self.store['to_extruder'],))
            return
        if ld['phase'] == 'gripped':
            if self._job().get('cut_hold') or not self._job().get('gripped'):
                ld['held'] = now if self._job().get('cut_hold') else None
                return                                   # the P3 goes back to the cut position: hold the filament still
            if ld.get('held') is not None and now - ld['held'] < 1.:
                return                                   # (its splice may start at once: seen in the next status)
            ld['phase'] = 'nozzle'
            short = self.cfg['load_short'] if self.cfg['load_trim'] else 0.
            ld.update({'done': 0., 'target': max(0., self.store['path'] - enc - short)})
        if ld['done'] >= ld['target'] - 1e-6:
            if ld.get('trims', 0) < self.cfg['load_trim']:
                # closed loop on the P3 encoder: the tip exactly at the nozzle (+ lead)
                if not self._settled(ld.get('moved_at', -1e9)):
                    return
                rest = self.store['path'] + self.cfg['lead'] - (self._job().get('encoder') or 0.)
                if 0.2 < rest <= 30.:
                    ld['trims'] = ld.get('trims', 0) + 1
                    self._printer('G1 E%.3f F%d' % (rest, int(self.cfg['load_speed'] * 60)))
                    ld['cmd'] = cmd_e + rest
                    ld['moved_at'] = now
                    return
                ld['trims'] = self.cfg['load_trim']
            self._restore_state()
            self._p3('JOB_LOADED PATH=%.2f' % (self.store['path'],))
            self._start_printing()
            return
        if self._margin(self.cfg['load_speed']) < 1.:
            return                                       # the P3 splices: wait with the next move
        step = min(self.cfg['load_step'], ld['target'] - ld['done'])
        self._printer('G1 E%.3f F%d' % (step, int(self.cfg['load_speed'] * 60)))
        ld['done'] += step
        ld['cmd'] = cmd_e + step
        ld['moved_at'] = now
    def _seg_rate(self):
        j = self._job()
        k = (j.get('segment') or 1) - 1
        rates = self.plan['rates'] if self.plan else []
        return rates[k] if 0 <= k < len(rates) else (rates[-1] if rates else 1.)
    def _full_rate(self, now, live_e, r_nom, scale):
        # string mm/s the printer takes at speed factor 100 %: the plan's average for this segment (it knows no
        # accelerations: 80 % of it) or what it really took lately, the highest of both (purge tower, infill)
        h = self.rate_hist
        f = self.pr.get('speed_factor') or 1.
        h.append((now, live_e, (h[-1][2] + f * (now - h[-1][0])) if h else 0.))
        while h[0][0] < now - 30.:
            h.pop(0)
        r, seen = 0., False
        for span in (6., 30.):
            a = next((x for x in h if x[0] >= now - span), h[-1])
            if now - a[0] >= 0.8 * min(span, 10.) and h[-1][2] - a[2] > 1.:
                r, seen = max(r, (live_e - a[1]) / (h[-1][2] - a[2])), True
        return max(0.05, scale * max(r, (0.8 if seen else 1.) * r_nom))
    def _tick_printing(self, now):
        j = self._job()
        live_e = self.pr.get('live_e', 0.)
        e = live_e - self.e0
        self.max_e = max(self.max_e, e)
        self.sync_base = self.e0
        if now - self.last_sync >= self.cfg['sync_every']:
            self.last_sync = now
            self._sync()
            self._send_chunk(e)
        self._answer_refs(now)
        caps = j.get('capabilities') or {}
        r_nom = max(self._seg_rate(), 0.05)              # filament rate of this segment at 100 %
        if self._tick_swap(j, now):
            return
        # P3 pause: resume once it has finished splicing and the buffer is full enough
        fs = j.get('feed_stall')
        if fs and fs.get('n') != self.feed_seen:
            # the filament stopped moving while the printer extrudes (P3 feed check): pause, the user checks and resumes
            self.feed_seen = fs.get('n')
            self._feed_stall(fs)
            return
        if self.paused_by_p3:
            usable_cap = caps.get('buffer_usable') or 0.
            if self.paused_reason.startswith('P3 feed'):
                if self.pr.get('paused'):
                    self.feed_paused = True
                elif self.feed_paused:               # the user resumed: the link takes over again
                    self.feed_paused = False
                    self.paused_by_p3 = False
                    self.paused_reason = ''
                return
            if self.paused_reason.startswith('P3 '):
                return                                   # P3 error: the user resumes
            # (cut_wait: the P3 needs the printer to use filament before it can cut)
            if (not j.get('splicing') and ((j.get('busy_s') or 0.) <= 0. or j.get('cut_wait')) and not j.get('starved')
                    and ((j.get('usable_level') or 0.) >= self.cfg['resume_level'] * usable_cap or j.get('cut_wait'))
                    and not self.lost):
                self._resume()
            return
        if self.pr.get('paused'):
            return                                       # paused by the user
        # speed: the P3 says how fast the printer may take filament now (rate_limit, string mm/s: while it splices the
        # buffer goes down to buffer_min + buffer_threshold; None: full speed)
        lim = j.get('rate_limit')
        r = self._full_rate(now, live_e, r_nom, j.get('scale') or 1.)
        want = 1. if lim is None else min(1., lim / r)
        if (self.factor >= 1.) != (want >= 1.) or want < self.factor - 0.1 or (
                abs(want - self.factor) > 0.03 and now - self.last_adjust >= 2.):
            self.factor = want
            self.last_adjust = now
        # someone else set the speed factor: M220 S100 comes from the file (slicers reset the speed at every tool
        # change, PrusaSlicer's wipe tower): ours again; any other value is the user's
        pf = self.pr.get('speed_factor')
        changed = pf is not None and (self.pf_seen is None or abs(pf - self.pf_seen) > 0.005)
        if pf is not None:
            self.pf_seen = pf
        self.sent_hist = [x for x in self.sent_hist if now - x[0] < 15.]
        ours = pf is not None and abs(pf - 1.) > 0.005 and any(abs(pf - x[1]) < 0.006 for x in self.sent_hist)
        # (ours: an earlier one of this host's own that arrives late; the last one is still on its way)
        if changed and not ours and self.sent_factor is not None and abs(pf - self.sent_factor) > 0.02:
            if abs(pf - 1.) > 0.005:
                self.user_factor = pf
                self._msg('P3: speed factor %d %% taken as the user\'s' % (round(100. * pf),))
            self.sent_factor = None
        f = max(self.cfg['min_factor'], min(self.user_factor, self.factor))
        if self.swap_factor is not None:
            f = min(f, self.swap_factor)            # (an exchange without a pause: below min_factor on purpose)
        if self.sent_factor is None or abs(f - self.sent_factor) > 0.02:
            self.sent_factor = f
            self.sent_hist.append((now, round(f, 2)))
            self._printer('M220 S%d' % (round(100. * f),))
        if j.get('starved'):
            self._pause('the P3 buffer is empty')
        elif j.get('rate_pause'):
            self._pause('the P3 needs time to splice')
    def _tick_ending(self, now):
        self._answer_refs(now)
        jst = self._job().get('state')
        if jst == 'ended' and not self.unload_sent:
            # (ended before its last cut: cut now; the piece goes as far as the buffer has room)
            self.unload_sent = True
            self._p3('JOB_CUTOFF')
            if self.sent_factor is not None and abs(self.sent_factor - self.user_factor) > 0.02:
                self._printer('M220 S%d' % (round(100. * self.user_factor),))
        elif jst == 'idle' and not self.unload_sent:
            # the P3 made its last cut during the print
            self.unload_sent = True
            self.state = 'done'
            self._msg('P3: done, the filament was cut off during the print: pull the rest out at the printer')
            if self.sent_factor is not None and abs(self.sent_factor - self.user_factor) > 0.02:
                self._printer('M220 S%d' % (round(100. * self.user_factor),))
        elif self.unload_sent and jst == 'idle':
            self.state = 'done'
            self._msg('P3: cut off, done: pull the rest of the filament out at the printer')
    def _tick_unload_pending(self, now):
        if self._job().get('state') == 'idle':
            # the P3 stopped with an empty path (the print ended before loading) or it restarted: nothing to cut
            self.state = 'done'
            self._msg('P3: the job ended before the filament was loaded: nothing to cut off (if the P3 restarted'
                      ' with filament in the path: "Home with cut" / "Home without cut" on its screen)')
            return
        if self._job().get('state') in ('ended', 'aborted', 'error'):
            try:
                self.cmd_unload()
            except RuntimeError as e:
                self.state = 'cancelled'
                self._msg('P3: %s, then SPLICER_UNLOAD' % (e,))
    def _tick_unload_wait(self, now):
        # SPLICER_UNLOAD: wait for the printer moves, then sync the purge and unload
        if self.pr.get('busy'):
            return
        if self.load.get('target') is None:
            self.load['target'] = 1
            self._p3('JOB_CUTOFF' + (' FORCE=1' if self.load.get('force') else ''))
            self.unload_sent = True
            self.state = 'ending'
    def _tick_cal_prepare(self, now):
        if self._job().get('state') == 'loading':
            self.state = 'cal_wait'
            if self.cal.get('single'):
                self._msg('P3 extruder calibration: go on at the P3 screen')
                return
            self._msg('P3 calibration: SPLICER_PUSH LENGTH=<mm> until the filament end is at the extruder gears,'
                      ' then SPLICER_FEED LENGTH=<mm> until the colour changes at the nozzle, then SPLICER_COLOR_SEEN')
    def _tick_cal_finish(self, now):
        if self.pr.get('busy'):
            return
        if not self.end_sent:
            self.end_sent = True
            self._p3('JOB_END')
            return
        if self._job().get('state') == 'ended' and not self.unload_sent:
            self.unload_sent = True
            self._p3('JOB_CUTOFF UNCLAMP=1')
        elif self.unload_sent and self._job().get('state') == 'idle':
            if 'unload_at' not in self.cal:
                self.cal['unload_at'] = now
                self._cal_unload()
            elif now - self.cal['unload_at'] >= 2.:
                self.state = 'done'
                self._msg('P3 calibration done')
    def _cal_unload(self):
        # only with the tube unclamped (confirmed by the user): the filament needs room behind the extruder
        tgt = self.pr.get('target')
        if not self._job().get('unclamped'):
            self._msg('P3 calibration: the tube was not confirmed as unclamped: no retraction, pull the filament out'
                      ' at the printer')
        elif tgt is not None and tgt < (self.pr.get('min_extrude') or 170.):
            self._msg('P3 calibration: the nozzle is off, no retraction: heat it and pull the filament out at the'
                      ' printer')
        else:
            back = (self.cal['hotend'] + self.cfg['cal_unload_extra']) / min(1.2, max(0.8, self.store.get('scale') or 1.))
            self._save_state()
            self._printer('G1 E%.2f F%d' % (self.cfg['cal_unload_extrude'], 300))
            while back > 0.01:
                step = min(50., back)
                self._printer('G1 E%.2f F%d' % (-step, round(60. * self.cfg['cal_unload_speed'])))
                back -= step
            self._restore_state()
            self._msg('P3 calibration: the filament is retracted behind the extruder: pull it out of the tube, then'
                      ' clamp the tube again')
        self._printer('M104 S0')
    def status(self):
        return {'state': self.state, 'calibrated': self.calibrated(), 'path': self.store.get('path'),
                'cal_missing': self.cal_missing(),
                'scale': self.store.get('scale'),
                'to_extruder': self.store.get('to_extruder'), 'factor': round(self.factor, 3),
                'paused_by_p3': self.paused_by_p3, 'reason': self.paused_reason, 'warnings': list(self.warnings),
                'swap': None if self.swap is None else {k: self.swap[k] for k in ('n', 'input', 'paused', 'cooling')},
                'segments': len(self.plan['segments']) if self.plan else 0, 'sent': self.sent,
                'shift': round(self.shift, 2), 'error': self.error,
                'clock': (lambda o: None if o is None else {'offset': round(o[0], 4), 'round_trip': round(o[1], 4)})(
                    self.clock_offset()),
                'refs_answered': len(self.ref_log)}
