# Printer side of the P3 link: a state machine without I/O. The Moonraker component (or a simulation)
# feeds it the printer's and the P3's status and the macro calls, calls tick() regularly and sends what
# it queues: G-code for the P3 (out_p3) and for the printer (out_printer), messages for the user (msgs).
#
# Print:   SPLICER_PRINT_START (macro; the printer is paused) -> plan the file, send it, JOB_START -> the P3
#          prepares -> automatic load (the P3 pushes the tip into the extruder gears, the printer pulls it
#          to the nozzle; not grabbed: the P3 pushes a bit further, up to grab_retries) -> JOB_LOADED, RESUME -> JOB_SYNC with the printer's filament position
#          (T= when it was read, on the P3's clock), plan sent
#          ahead in chunks, tool changes re-anchor the plan (JOB_SHIFT for extrusion the file does not show),
#          speed limited while the P3 splices, slow down / pause when its buffer margin runs out, automatic
#          resume -> SPLICER_PRINT_END -> JOB_END, JOB_CUTOFF (no retraction; the rest is pulled out at the printer).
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
import math, os, re
try:
    from . import planner as _planner
except ImportError:                     # used outside the package (simulation, tests)
    import planner as _planner

DEFAULTS = {
    'sync_every': 0.5,          # s between JOB_SYNC
    'chunk_ahead': 6000.,       # plan sent this far (mm) ahead of the printer
    'chunk_max': 40,            # segments per JOB_ADD_SEGMENTS
    'load_speed': 5.,           # mm/s the printer pulls while loading (<= the P3 feed)
    'load_step': 10.,           # mm per load move
    'load_into_gears': 3.,      # the P3 pushes the tip this far past the extruder gears' entry
    'manual_load_gap': 20.,     # manual load with a stored calibration: the P3 pushes the tip to this far before
                                # the stored gears position, the user does the rest (screen shows the distances)
    'grab_check': 30.,          # after this much the encoder must have moved
    'grab_min': 0.5,            # ... at least this share of it
    'grab_retries': 2,          # not grabbed: the P3 pushes grab_push mm further, the extruder tries again
    'grab_push': 10.,
    'slow_margin': 20.,         # s: below this the speed goes down step by step
    'pause_margin': 3.,         # s: below this the printer pauses
    'restore_margin': 60.,      # s: above this (and no splice) the speed goes up again
    'factor_step': 0.8,
    'min_factor': 0.4,
    'rate_safety': 0.9,         # while the P3 splices: printer filament rate <= this x max_rate
    'resume_level': 0.8,        # resume after a P3 pause with this share of the usable buffer
    'p3_timeout': 10.,          # s without P3 status: pause
    'anchor_threshold': 1.0,    # mm: tool change position differs more -> JOB_SHIFT
    'cal_first': 200., 'cal_second': 400., 'cal_load_out': 100.,
    # end of the calibration (nozzle hot, over the purge spot): the printer purges this slowly while the P3 cuts
    # and pushes the cut piece out of its drive (the buffer never fills up)
    'cutoff_purge': 160., 'cutoff_purge_speed': 3.,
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
    'splice_offset': 0., 'tool_map': '', 'inputs': 8, 'lead': 0.,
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
    # auto_load: 0 (or not calibrated yet): manual load with the wizard on the P3 screen / SPLICER_FEED, SPLICER_LOADED
    'auto_load': 1,
    # nozzle: every extruder move of this host waits until the nozzle is within hot_margin of its target; a
    # target below the printer's min_extrude_temp is refused (nothing is extruded cold)
    'hot_margin': 5.,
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
        self.gone = False           # the print stopped before it started; the P3 keeps the job
        self.gone_prompt = False    # 'restart or cancel' dialog shown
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
        self.cap_factor = 1.
        self.sent_factor = None
        self.pf_seen = None             # printer speed factor last seen
        self.user_factor = 1.
        self.last_adjust = -1e9
        self.paused_by_p3 = False
        self.paused_reason = ''
        self.load = {}
        self.tool_changes = 0
        self.cur_tool = None
        self.shift = 0.
        self.warnings = []
        self.error = ''
        self.cal = {}
        self.manual = False
        self.unload_sent = False
        self.end_sent = False
        self.lost = False
        self.sync_base = None
    # ---- inputs
    def on_p3_status(self, st, now):
        self.p3 = st
        self.p3_time = now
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
    # ---- print
    def on_print_start(self, path, now=0.):
        if self.gone and self.state in ('prepare', 'manual_load'):
            return self._resume_job(path, now)
        if self.state not in ('idle', 'done', 'error'):
            raise RuntimeError("P3: busy (%s)" % (self.state,))
        if self._job().get('state') not in (None, 'idle'):
            raise RuntimeError("P3: the P3 job is %s (finish or reset it first)" % (self._job().get('state'),))
        if isinstance(path, str):
            with open(path, errors='replace') as f:
                lines = f.read().splitlines()
        else:
            lines = list(path)
        errors, warns = _planner.verify(lines, self.pr.get('min_extrude') or 170., self.planner.start_marker)
        if errors:
            raise RuntimeError('; '.join(errors))
        short = self.first_short(self.planner.plan(lines))
        if short:
            raise RuntimeError(short)
        self._reset()
        self.file_temp = _file_temp(lines, self.pr.get('min_extrude') or 170.)
        for w in warns:
            self._msg('P3 file: ' + w)
        plan = self.planner.plan(lines)
        self.plan = plan
        caps = self._job().get('capabilities') or {}
        self.warnings = _planner.preflight(plan, caps)
        for w in self.warnings:
            self._msg('P3 plan: ' + w)
        self.manual = not self.calibrated() or not self.cfg['auto_load']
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
        manual = not self.calibrated() or not self.cfg['auto_load']
        mats = ','.join('%d:%s' % (i, m.replace(' ', '_')) for i, m in sorted(plan['materials'].items()))
        # from the stored calibration (per printer): automatic into the gears, manual up to manual_load_gap before
        # them; not calibrated: the P3's own load_out
        if not self.calibrated():
            load_out = None
        elif manual:
            load_out = max(0., self.store['to_extruder'] - self.cfg['manual_load_gap'])
        else:
            load_out = self.store['to_extruder'] + self.cfg['load_into_gears']
        line = 'JOB_START'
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
        name = os.path.basename(path) if isinstance(path, str) else ''
        if name:
            line += ' NAME=%s' % (''.join(c if c.isalnum() or c in '._-' else '_' for c in name)[:40],)
        return line
    def _resume_job(self, path, now):
        # the print was started again after it stopped before it started: the P3 still has the job; same file and
        # parameters -> it goes on with it (no new JOB_START), else refused
        if isinstance(path, str):
            with open(path, errors='replace') as f:
                lines = f.read().splitlines()
        else:
            lines = list(path)
        plan = self.planner.plan(lines)
        sig = (self._start_line(plan, path), [list(x) for x in plan['segments']])
        if sig != self.start_sig:
            self.gone_prompt = False                # the dialog again
            raise RuntimeError('the P3 has the job of %s prepared and this print differs from it: restart that'
                               ' print or cancel the P3 job (SPLICER_UNLOAD) first' % (self.job_file or 'a print',))
        self.gone = False
        self._close_gone_prompt()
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
        if self.state in ('prepare', 'manual_load'):
            # the print stopped before it started: the P3 keeps the job, the user restarts the print or cancels
            self.gone = True
            return
        self._end_job()
    def _end_job(self):
        self._close_gone_prompt()
        self.gone = False
        if self.cold_prompt:
            self.cold_prompt = False
            self._printer('RESPOND TYPE=command MSG="action:prompt_end"')
        if self.state in ('prepare', 'loading', 'printing', 'manual_load'):
            if self.state == 'printing':
                self._p3('JOB_SYNC E=%.2f' % (self.max_e,))
            self._p3('JOB_END')
            self.state = 'cancelled'
            self._msg('P3: print cancelled. SPLICER_UNLOAD: the P3 cuts the filament off')
    def cmd_loaded(self):
        # manual load done: the tip is at the nozzle
        if self.state != 'manual_load':
            raise RuntimeError("SPLICER_LOADED: not waiting for a manual load (%s)" % (self.state,))
        self._p3('JOB_LOADED NOZZLE=%.1f' % (self.cfg['lead'],))
        self._start_printing()
    def cmd_unload(self):
        # after a cancel or an error: the P3 cuts the string off (no purge, no retraction)
        if self.gone and self.state in ('prepare', 'manual_load'):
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
        self._reset()
        self._p3('JOB_ADD_SEGMENTS SEGMENTS=%d:%.1f,%d:%.1f LAST=1' % (a, self.cfg['cal_first'], b, self.cfg['cal_second']))
        # END_OUT=0: no last cut, the scale step runs past the plan; the cut-off follows with a purge
        line = 'JOB_START LOAD_OUT=%.1f END_OUT=0 NAME=calibration' % (load_out or self.cfg['cal_load_out'],)
        if material:
            m = ''.join(c for c in str(material) if c.isalnum())[:12] or 'PLA'
            line += ' MATERIALS=%d:%s,%d:%s' % (a, m, b, m)
        self._p3(line)
        self.state = 'cal_prepare'
        self.cal = {'a': a, 'b': b, 'fed': 0.}
        self._msg('P3 calibration: the P3 prepares a string with a colour change (input %d -> %d)' % (a, b))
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
    def cmd_feed(self, length):
        # the printer's extruder feeds (length > 0) or retracts (< 0: back to the colour change after an overshoot;
        # the filament stays feed_keep mm in the gears)
        if self.state != 'cal_wait':
            raise RuntimeError("SPLICER_FEED: only during SPLICER_CALIBRATE")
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
    def _feed(self, length):
        if length < 0 and 'to_extruder' not in self.cal:
            raise RuntimeError("SPLICER_FEED: nothing extruded yet")
        if 'to_extruder' not in self.cal:
            enc = self._job().get('encoder')
            if enc is None:
                raise RuntimeError("SPLICER_FEED: no encoder position from the P3")
            self.cal['to_extruder'] = enc          # the tip sits at the extruder gears now
            self._p3('JOB_FEED GRIPPED=1')         # the P3 refuses retracting from now on
        self._printer('SAVE_GCODE_STATE NAME=P3_HOST')
        self._printer('M83')
        self._printer('G1 E%.2f F%d' % (length, 300))
        self._printer('RESTORE_GCODE_STATE NAME=P3_HOST')
        self.cal['fed'] += length
        self.cal['moved_at'] = self.now
    def cmd_color_seen(self):
        if self.state != 'cal_wait' or ('to_extruder' not in self.cal and not self.cal.get('defer')):
            raise RuntimeError("SPLICER_COLOR_SEEN: feed with SPLICER_FEED first")
        self._cal_do('SPLICER_COLOR_SEEN', self._color_seen)
    def _color_seen(self):
        if 'to_extruder' not in self.cal:
            raise RuntimeError("SPLICER_COLOR_SEEN: feed with SPLICER_FEED first")
        j = self._job()
        jc = (j.get('joint_c') or [None])[0]
        if jc is None or j.get('encoder') is None:
            raise RuntimeError("SPLICER_COLOR_SEEN: no joint / encoder from the P3")
        path = j['encoder'] - jc
        if path <= self.cal['to_extruder']:
            raise RuntimeError("SPLICER_COLOR_SEEN: nozzle %.0f mm not past the extruder %.0f mm"
                               % (path, self.cal['to_extruder']))
        self.store['path'] = round(path, 1)
        self.store['to_extruder'] = round(self.cal['to_extruder'], 1)
        self._p3('JOB_LOADED PATH=%.2f' % (path,))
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
        if self.state in ('prepare', 'manual_load'):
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
        info = (round(temp), round(tgt), bool(self.pr.get('printing')), self.cold_prompt, round(heat))
        last = getattr(self, 'host_sent', (None, -1e9))
        if (info != last[0] and (now - last[1] >= 2. or info[3] != (last[0] or (0,) * 5)[3])) or now - last[1] >= 10.:
            self.host_sent = (info, now)
            # ASK=1: the P3 screen asks to heat the nozzle (to HEAT, the print file's temperature) for loading
            self._p3('JOB_HOST NOZZLE=%.0f TARGET=%.0f MIN=%.0f PRINTING=%d HEAT=%.0f ASK=%d'
                     % (temp, tgt, self.pr.get('min_extrude') or 170., 1 if info[2] else 0, heat,
                        1 if self.cold_prompt else 0))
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
        if action == 'grab_test':
            # +-1 mm on the extruder to see on the P3 encoder whether the gears hold the filament; with a cold
            # nozzle as a stepper move (FORCE_MOVE, [force_move] in p3_host.cfg): the tip is only in the gears
            if abs(length) > 2.:
                raise RuntimeError('grab test: at most 2 mm')
            if self.state not in ('cal_wait', 'manual_load'):
                raise RuntimeError('grab test only while loading by hand (%s)' % (self.state,))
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
            if self.state == 'manual_load':
                self._hot('extrude')
                fed = self.load.get('manual_fed', 0.)
                if length < 0:
                    self._check_back(fed, length)
                self._p3('JOB_FEED GRIPPED=1')
                self.load['manual_fed'] = fed + length
                self._printer('SAVE_GCODE_STATE NAME=P3_HOST')
                self._printer('M83')
                self._printer('G1 E%.2f F%d' % (length, 300))
                self._printer('RESTORE_GCODE_STATE NAME=P3_HOST')
                return '%s %.0f mm%s' % ('extruding' if length > 0 else 'retracting', abs(length), self._heating_note())
            raise RuntimeError('the printer loads by itself now (%s)' % (self.state,))
        if action == 'color_seen':
            self.cmd_color_seen()
            if self.state == 'cal_scale':
                return 'colour change saved: measuring the scale'
            return 'colour change: saved once the encoder is steady'
        if action == 'loaded':
            self.cmd_loaded()
            return 'loaded: printing'
        raise RuntimeError('unknown request %s' % (action,))
    def _tick_prepare(self, now):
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
        if self.manual:
            self.state = 'manual_load'
            if self.calibrated():
                self._msg('P3: manual load (auto_load 0): the tip is %.0f mm before the extruder gears (stored %.1f mm);'
                          ' on the P3 screen: to the gears, Gripped, extrude to the nozzle (stored %.1f mm), Loaded'
                          ' (or SPLICER_PUSH / SPLICER_FEED, then SPLICER_LOADED)'
                          % (self.cfg['manual_load_gap'], self.store['to_extruder'], self.store['path']))
            else:
                self._msg('P3: not calibrated: feed the filament to the nozzle by hand (printer extrude), then'
                          ' SPLICER_LOADED (or cancel and run SPLICER_CALIBRATE first)')
            return
        self.state = 'loading'
        short = self.cfg['load_short'] if self.cfg['load_trim'] else 0.
        self.load = {'done': 0., 'target': self.store['path'] - self.store['to_extruder'] - short,
                     'enc0': self._job().get('encoder') or 0., 'cmd': None, 'checked': False}
        self._save_state()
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
        ld = self.load
        cmd_e = self.pr.get('cmd_e', 0.)
        live_e = self.pr.get('live_e', 0.)
        if ld['cmd'] is not None and live_e < ld['cmd'] - 0.05:
            return                                       # previous load move still running
        enc = self._job().get('encoder') or 0.
        if ld.get('push_until') is not None:
            # the P3 pushes the tip further (it may stop at the gears: wait for the time, not the encoder)
            if now < ld['push_until'] or self._job().get('step') == 'push':
                return
            ld.update({'push_until': None, 'enc0': enc, 'done': 0., 'checked': False})
        if not ld['checked'] and ld['done'] >= self.cfg['grab_check']:
            ld['checked'] = True
            moved = enc - ld['enc0']
            if moved < self.cfg['grab_min'] * ld['done'] and ld.get('retries', 0) < self.cfg['grab_retries']:
                # the tip stopped short of the gears (encoder error): push it a bit further, try again
                ld['retries'] = ld.get('retries', 0) + 1
                ld['push_until'] = now + 3.
                self._p3('JOB_FEED LENGTH=%.1f' % (self.cfg['grab_push'],))
                self._msg('P3: the extruder did not grab the filament: the P3 pushes %.0f mm further (try %d)'
                          % (self.cfg['grab_push'], ld['retries']))
                return
            if moved < self.cfg['grab_min'] * ld['done']:
                self._restore_state()
                self.state = 'manual_load'
                self._msg('P3: the extruder does not pull the filament (encoder %.0f of %.0f mm): feed it to'
                          ' the nozzle by hand, then SPLICER_LOADED' % (moved, ld['done']))
                return
        if ld['checked'] and not ld.get('gripped_sent'):
            ld['gripped_sent'] = True
            self._p3('JOB_FEED GRIPPED=1')              # the P3 keeps the buffer full from now on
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
        # P3 pause: resume once it has finished splicing and the buffer is full enough
        if self.paused_by_p3:
            usable_cap = caps.get('buffer_usable') or 0.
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
        # speed: capped while the P3 splices, lowered when the margin shrinks
        max_rate = caps.get('max_rate') or 0.
        self.cap_factor = min(1., self.cfg['rate_safety'] * max_rate / r_nom) if (j.get('splicing') and max_rate) else 1.
        cur = self.user_factor * min(self.factor, self.cap_factor)
        margin = self._margin(r_nom * cur)
        if now - self.last_adjust >= 2.:
            if margin < self.cfg['slow_margin'] and self.factor > self.cfg['min_factor']:
                self.factor = max(self.cfg['min_factor'], self.factor * self.cfg['factor_step'])
                self.last_adjust = now
            elif margin > self.cfg['restore_margin'] and not j.get('splicing') and self.factor < 1.:
                self.factor = min(1., self.factor / self.cfg['factor_step'])
                self.last_adjust = now
        # someone else set the speed factor: M220 S100 comes from the file (slicers reset the speed at every tool
        # change, PrusaSlicer's wipe tower): ours again; any other value is the user's
        pf = self.pr.get('speed_factor')
        changed = pf is not None and (self.pf_seen is None or abs(pf - self.pf_seen) > 0.005)
        if pf is not None:
            self.pf_seen = pf
        if changed and self.sent_factor is not None and abs(pf - self.sent_factor) > 0.02:
            if abs(pf - 1.) > 0.005:
                self.user_factor = pf
                self._msg('P3: speed factor %d %% taken as the user\'s' % (round(100. * pf),))
            self.sent_factor = None
        f = self.user_factor * min(self.factor, self.cap_factor)
        if self.sent_factor is None or abs(f - self.sent_factor) > 0.02:
            self.sent_factor = f
            self._printer('M220 S%d' % (round(100. * f),))
        if j.get('starved'):
            self._pause('the P3 buffer is empty')
        elif self._margin(r_nom * f) < self.cfg['pause_margin'] and not j.get('cut_wait'):
            # (cut_wait: the P3 waits for the printer to make room in the buffer before it cuts: slow, not pause)
            self._pause('the P3 needs time to splice (margin %.0f s)' % (self._margin(r_nom * f),))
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
            p, v = self.cfg['cutoff_purge'], self.cfg['cutoff_purge_speed']
            self._p3('JOB_CUTOFF WAIT=%.0f' % (p / v + 30.,))
            self._save_state()
            self._printer('G1 E%.2f F%d' % (p, round(60. * v)))
            self._restore_state()
            self.max_e += p
        elif self.unload_sent and self._job().get('state') == 'idle':
            self.state = 'done'
            self._msg('P3 calibration done: pull the rest of the filament out at the printer')
    def status(self):
        return {'state': self.state, 'calibrated': self.calibrated(), 'path': self.store.get('path'),
                'scale': self.store.get('scale'),
                'to_extruder': self.store.get('to_extruder'), 'factor': round(min(self.factor, self.cap_factor), 3),
                'paused_by_p3': self.paused_by_p3, 'reason': self.paused_reason, 'warnings': list(self.warnings),
                'segments': len(self.plan['segments']) if self.plan else 0, 'sent': self.sent,
                'shift': round(self.shift, 2), 'error': self.error,
                'clock': (lambda o: None if o is None else {'offset': round(o[0], 4), 'round_trip': round(o[1], 4)})(
                    self.clock_offset()),
                'refs_answered': len(self.ref_log)}
