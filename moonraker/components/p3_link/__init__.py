# Moonraker component "p3_link": the printer side of the P3 filament splicer link.
#
# Connects to the P3's Moonraker over WebSocket (JSON-RPC: subscribe p3_job, send G-code), follows this
# printer's Klipper (motion_report, toolhead, gcode_move, print_stats, pause_resume) and runs the state
# machine of core.py: splice plan from the print file, loading, JOB_SYNC, speed limits, pause/resume,
# calibration, unload. Macros (config/p3_host.cfg) call the remote methods p3_*.
#
# moonraker.conf:
#   [p3_link]
#   host: p3.local            # mDNS name or IP address of the P3
#   port: 80                  # the P3's Moonraker (80 behind nginx, 7125 direct)
#   #api_key:                 # if the P3's Moonraker requires one
#   #tool_map: 0:1, 1:2       # tool -> P3 input (default T<n> -> input n+1)
#   #splice_offset: 0         # mm: joint later (+) / earlier (-) than the tool change; the P3 screen (Menu > Splice
#                             # offset) overrides it from the next print on
#   #lead: 0                  # mm purged while loading before the print's E=0
#   #end_margin: 50           # mm the filament's tail is still in the extruder gears when the print ends
#   #pause_cmd: PAUSE / resume_cmd: RESUME
#   #cancel_cmd: CANCEL_PRINT   (P3 job stopped on the P3, failed, or a P3 error)
#   #on_p3_error: cancel      # a P3 error while printing cancels the print; pause: keep it paused instead
#   #swap_standby_temp: 150   # C: nozzle while the P3 exchanges filament (part fan at swap_fan_speed until there)
#   #swap_fan_speed: 1.0
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from __future__ import annotations
import asyncio, json, logging, os, re, socket, time
from . import core as p3core

DB_NS = 'p3_link'
TICK = 0.25
OBJECTS = {'motion_report': ['live_position', 'live_extruder_velocity'], 'toolhead': ['position'],
           'gcode_move': ['speed_factor'], 'print_stats': ['state', 'filename'],
           'pause_resume': ['is_paused'], 'extruder': ['can_extrude', 'temperature', 'target'], 'fan': ['speed']}

class P3Link:
    def __init__(self, config):
        self.server = config.get_server()
        self.eventloop = self.server.get_event_loop()
        self.host = config.get('host', 'p3.local')
        self.port = config.getint('port', 80)
        self.api_key = config.get('api_key', None)
        self.reconnect = config.getfloat('reconnect_delay', 5.)
        cfg = {}
        for key, default in p3core.DEFAULTS.items():
            if isinstance(default, str):
                cfg[key] = config.get(key, default)
            elif isinstance(default, int) and not isinstance(default, bool):
                cfg[key] = config.getint(key, default)
            else:
                cfg[key] = config.getfloat(key, default)
        self.cfg = cfg
        self.store = {}
        self.core = p3core.Core(cfg, self.store)
        self.klippy_apis = self.server.lookup_component('klippy_apis')
        self.database = self.server.lookup_component('database')
        self.database.register_local_namespace(DB_NS)
        self.ws = None
        self.rpc_id = 0
        self.pending = {}
        self.p3_status = {}
        self.pr = {}
        self.print_state = None
        self.closing = False
        self.sending = False
        self.tasks = []
        self._printer_lock = self._printer_task = None
        self.server.register_event_handler('server:klippy_ready', self._klippy_ready)
        self.server.register_event_handler('server:status_update', self._status_update)
        for name in ('print_start', 'tool', 'print_end', 'calibrate', 'push', 'feed', 'color_seen', 'load_retry',
                     'unload', 'status', 'swap'):
            self.server.register_remote_method('p3_' + name, getattr(self, '_rm_' + name))
        self.server.register_endpoint('/server/p3/status', ['GET'], self._ep_status)
    async def component_init(self):
        saved = await self.database.get_item(DB_NS, 'calibration', {})
        if isinstance(saved, dict):
            self.store.update(saved)
        self.tasks.append(self.eventloop.create_task(self._p3_loop()))
        self.tasks.append(self.eventloop.create_task(self._tick_loop()))
    async def close(self):
        self.closing = True
        for t in self.tasks + ([self._printer_task] if self._printer_task else []):
            t.cancel()
        if self.ws is not None:
            self.ws.close()
    # ---- printer (Klipper on this host)
    async def _klippy_ready(self):
        try:
            st = await self.klippy_apis.subscribe_objects(OBJECTS)
            self._status_update(st)
            cf = await self.klippy_apis.query_objects({'configfile': ['settings']})
            st = (cf.get('configfile') or {}).get('settings') or {}
            self.pr['tower'] = st.get('p3_tower')       # purge tower speed / temperature (None: not set up)
            # the printer's own idle timeout (set back after a filament exchange)
            self.pr['idle_timeout'] = float((st.get('idle_timeout') or {}).get('timeout', 600.))
            ex = st.get('extruder') or {}
            if 'min_extrude_temp' in ex:
                self.pr['min_extrude'] = float(ex['min_extrude_temp'])
        except Exception:
            logging.exception('p3_link: subscribe')
    def _status_update(self, st, *args):
        th = st.get('toolhead') or {}
        if 'position' in th:
            self.pr['cmd_e'] = th['position'][3]
        mr = st.get('motion_report') or {}
        if 'live_position' in mr:
            e = mr['live_position'][3]
            # Klipper reports exactly 0 when the extruder has no recent move (homing after a long pause): not a position
            if e != 0. or abs(self.pr.get('cmd_e', 0.)) < 1.:
                self.pr['live_e'] = e
                self.core.on_live_e(time.monotonic(), e)
        gm = st.get('gcode_move') or {}
        if 'speed_factor' in gm:
            self.pr['speed_factor'] = gm['speed_factor']
        pr = st.get('pause_resume') or {}
        if 'is_paused' in pr:
            self.pr['paused'] = pr['is_paused']
        ps = st.get('print_stats') or {}
        if 'state' in ps:
            self.pr['printing'] = ps['state'] in ('printing', 'paused')
            prev, self.print_state = self.print_state, ps['state']
            if prev != ps['state']:
                logging.info('p3_link: print state %s -> %s', prev, ps['state'])
            if prev != 'cancelled' and ps['state'] == 'cancelled':
                self.core.on_cancel()
            if prev != 'complete' and ps['state'] == 'complete':
                # the end G-code had no SPLICER_PRINT_END: end the P3 job now (nothing happens if it was ended)
                self.core.on_print_end()
        if 'filename' in ps:
            self.pr['filename'] = ps['filename']
        if 'state' in ps and ps['state'] == 'printing' and prev not in ('printing', 'paused', None):
            # a print starts: check the file's start G-code before the printer heats up
            self.tasks.append(self.eventloop.create_task(self._verify_print(self.pr.get('filename') or '')))
        ex = st.get('extruder') or {}
        if 'temperature' in ex:
            self.pr['temp'] = ex['temperature']
        if 'target' in ex:
            self.pr['target'] = ex['target']
        fan = st.get('fan') or {}
        if 'speed' in fan:
            self.pr['fan'] = fan['speed']
    async def _gcode(self, script):
        try:
            await self.klippy_apis.run_gcode(script)
        except Exception as e:
            logging.info('p3_link: printer G-code %s failed: %s', script, e)
            self.core.msgs.append('P3 link: printer refused %s: %s' % (script, e))
    async def _respond(self, msg):
        logging.info('p3_link: %s', msg)
        msg = msg.replace('"', "'").replace('\n', ' ')     # (a line break makes the RESPOND malformed)
        try:
            await self.klippy_apis.run_gcode('RESPOND MSG="%s"' % (msg,))
        except Exception:
            pass
    # ---- P3 (its Moonraker over WebSocket)
    def _url(self):
        return 'ws://%s:%d/websocket' % (self.host, self.port)
    async def _resolve(self):
        # mDNS names (*.local) go through the system resolver (nss-mdns); resolved on every reconnect
        loop = asyncio.get_running_loop()
        infos = await loop.run_in_executor(None, socket.getaddrinfo, self.host, self.port, socket.AF_INET)
        return infos[0][4][0]
    async def _p3_loop(self):
        from tornado import websocket as tornado_ws
        from tornado.httpclient import HTTPRequest
        while not self.closing:
            try:
                addr = await self._resolve()
                headers = {'X-Api-Key': self.api_key} if self.api_key else {}
                req = HTTPRequest('ws://%s:%d/websocket' % (addr, self.port), headers=headers,
                                  connect_timeout=5.)
                self.ws = await tornado_ws.websocket_connect(req)
                logging.info('p3_link: connected to %s (%s)', self.host, addr)
                fut = self._rpc('printer.objects.subscribe', {'objects': {'p3_job': None}})
                reader = self.eventloop.create_task(self._read())
                res = await asyncio.wait_for(fut, 10.)
                self._p3_update((res or {}).get('status', {}))
                await reader
            except asyncio.CancelledError:
                raise
            except Exception as e:
                logging.info('p3_link: P3 connection: %r', e, exc_info=os.environ.get('P3_LINK_DEBUG') is not None)
            self.ws = None
            for f in self.pending.values():
                if not f.done():
                    f.set_exception(ConnectionError('P3 connection lost'))
            self.pending = {}
            await asyncio.sleep(self.reconnect)
    async def _read(self):
        while True:
            msg = await self.ws.read_message()
            if msg is None:
                return
            try:
                data = json.loads(msg)
            except ValueError:
                continue
            if 'id' in data and data['id'] in self.pending:
                f = self.pending.pop(data['id'])
                if 'error' in data:
                    f.set_exception(RuntimeError(data['error'].get('message', str(data['error']))))
                else:
                    f.set_result(data.get('result'))
            elif data.get('method') == 'notify_status_update':
                self._p3_update(data['params'][0])
            elif data.get('method') == 'notify_klippy_disconnected':
                self.p3_status = {}
            elif data.get('method') == 'notify_klippy_ready':
                # the P3's Klipper restarted: subscribe again for its full status (updates only carry changes)
                self.tasks.append(self.eventloop.create_task(self._p3_resubscribe()))
    async def _p3_resubscribe(self):
        try:
            res = await asyncio.wait_for(self._rpc('printer.objects.subscribe', {'objects': {'p3_job': None}}), 10.)
        except Exception as e:
            logging.info('p3_link: P3 resubscribe: %r', e)
            return
        self.p3_status = {}
        self._p3_update((res or {}).get('status', {}))
        logging.info('p3_link: P3 Klipper ready again, status subscribed')
    def _rpc(self, method, params):
        self.rpc_id += 1
        f = asyncio.get_running_loop().create_future()
        self.pending[self.rpc_id] = f
        self.ws.write_message(json.dumps({'jsonrpc': '2.0', 'method': method, 'params': params,
                                          'id': self.rpc_id}))
        return f
    def _p3_update(self, st):
        job = st.get('p3_job')
        if job is None:
            return
        self.p3_status.update(job)
        self.core.on_p3_status(dict(self.p3_status), time.monotonic())
    async def _clock_query(self):
        # the P3 Klipper's eventtime against this host's clock (round trip measured; the core keeps the fastest)
        try:
            h0 = time.monotonic()
            res = await asyncio.wait_for(self._rpc('printer.objects.query', {'objects': {'webhooks': ['state']}}), 5.)
            h1 = time.monotonic()
        except Exception:
            return
        et = (res or {}).get('eventtime')
        if et is not None:
            self.core.clock_sample(h0, h1, float(et))
    async def _p3_gcode(self, script):
        if self.ws is None:
            raise ConnectionError('no connection to the P3')
        return await asyncio.wait_for(self._rpc('printer.gcode.script', {'script': script}), 60.)
    # ---- tick: core state machine, queued commands
    async def _tick_loop(self):
        while not self.closing:
            await asyncio.sleep(TICK)
            if self.sending:
                continue
            self.sending = True
            try:
                pr = dict(self.pr)
                pr['busy'] = abs(pr.get('cmd_e', 0.) - pr.get('live_e', 0.)) > 0.05
                self.core.on_printer_status(pr)
                now = time.monotonic()
                self.core.tick(now)
                self._prep_progress()
                if self.ws is not None and self.core.clock_due(now):
                    self.eventloop.create_task(self._clock_query())
                await self._flush()
            except Exception:
                logging.exception('p3_link: tick')
            finally:
                self.sending = False
    def _prep_progress(self):
        # pre-processing progress straight to the console (Moonraker's gcode response broadcast): a message
        # through Klipper would wait behind a running M190 / M109 of the start G-code
        ev = self.core.prep_events
        while ev:
            m = ev.pop(0)
            logging.info('p3_link: %s', m)
            self.server.send_event('server:gcode_response', '// ' + m)
    async def _flush(self):
        if getattr(self, '_flush_lock', None) is None:
            self._flush_lock = asyncio.Lock()
        async with self._flush_lock:
            await self._flush_locked()
        if self.core.state != 'printing':
            await self._printer_flush()
        elif (self.core.out_printer or self.core.msgs) and (self._printer_task is None or self._printer_task.done()):
            # while printing in the background: JOB_SYNC to the P3 goes on during a long macro
            self._printer_task = self.eventloop.create_task(self._printer_flush())
    async def _flush_locked(self):
        c = self.core
        while c.out_p3:
            line = c.out_p3.pop(0)
            try:
                await self._p3_gcode(line)
            except Exception as e:
                c.msgs.append('P3 refused %s: %s' % (line.split()[0], e))
                if line.startswith(('JOB_START', 'JOB_ADD_SEGMENTS')) and c.state == 'prepare':
                    # the job never started on the P3: nothing of it is kept there (no 'restart the print' later)
                    c.out_p3 = [l for l in c.out_p3 if not l.startswith(('JOB_ADD_SEGMENTS', 'JOB_START'))]
                    c.state, c.error = 'error', str(e)
                if line.startswith('JOB_START') and self.print_state in ('printing', 'paused'):
                    # the P3 does not take the print: it would wait paused for a load that never comes
                    self.tasks.append(self.eventloop.create_task(self._fail_print([self._start_refused(e)])))
                elif line.startswith('JOB_ADD_SEGMENTS') and self.print_state in ('printing', 'paused'):
                    # the rest of the plan is missing on the P3: it would go on in one colour (and every later
                    # chunk is refused too), so the print stops here
                    self.tasks.append(self.eventloop.create_task(self._fail_print(
                        ['the P3 refused the next part of the splice plan: %s' % (e,)])))
        if self.store != getattr(self, '_saved', None):
            self._saved = dict(self.store)
            self.database.insert_item(DB_NS, 'calibration', dict(self.store))
    async def _printer_flush(self):
        # queued printer G-code and messages, in order. Klipper answers only when the running macro has finished
        # (minutes during a long one)
        if self._printer_lock is None:
            self._printer_lock = asyncio.Lock()
        c = self.core
        async with self._printer_lock:
            while c.out_printer:
                line = c.out_printer.pop(0)
                if line.startswith('M220 ') and any(l.startswith('M220 ') for l in c.out_printer):
                    continue                    # a newer speed waits behind it
                await self._gcode(line)
            while c.msgs:
                m = c.msgs.pop(0)
                if m.startswith('!! '):
                    await self._respond_error(m[3:])
                else:
                    await self._respond(m)
    async def _respond_error(self, msg):
        # straight to the console (Mainsail shows '!! ' in red, Moonraker's gcode store keeps it): a RESPOND would
        # wait until Klipper finishes the running G-code line (minutes during an M190 / M109 wait)
        logging.info('p3_link: error: %s', msg)
        self.server.send_event('server:gcode_response', '!! ' + msg)
    async def _fail_print(self, errors, running=False):
        # the print cannot run with the P3: the errors on the console, then the print is cancelled. running: called
        # from the print itself (SPLICER_PRINT_START), so it runs even when print_stats has not reported it yet
        errors = [e if e.startswith('P3') else 'P3: %s' % (e,) for e in errors]
        for e in errors:
            await self._respond_error(e)
        await self._respond_error('P3: print cancelled')
        if running or self.print_state in ('printing', 'paused'):
            await self._gcode(self.cfg['cancel_cmd'])
            await self._cancel_dialog(errors)
    async def _cancel_dialog(self, errors):
        # why the print was cancelled, as a dialog in Mainsail / Fluidd (the console lines scroll away)
        q = lambda t: t.replace('"', "'").replace('\n', ' ')
        lines = ['prompt_end', 'prompt_begin P3: print cancelled']
        for e in errors:
            e = e[4:] if e.startswith('P3: ') else e
            lines += ['prompt_text %s' % (q(e[i:i + 400]),) for i in range(0, len(e), 400)]
        lines += ['prompt_footer_button Close|RESPOND TYPE=command MSG=action:prompt_end|primary', 'prompt_show']
        for l in lines:
            await self._gcode('RESPOND TYPE=command MSG="action:%s"' % (l,))
    def _start_refused(self, e):
        m = re.search(r'first segment too short: ([\d.]+) mm of string, at least ([\d.]+)', str(e))
        if m and self.core.plan:
            short = self.core.first_short(self.core.plan, need=float(m.group(2)))
            if short:
                return short
        return 'the P3 refused the job: %s' % (e,)
    def _gcode_path(self, filename):
        fm = self.server.lookup_component('file_manager')
        return os.path.join(fm.get_directory('gcodes'), filename or '')
    async def _verify_print(self, filename):
        if not filename:
            return
        path = self._gcode_path(filename)
        def check():
            prep = self.core.prepare(path, report=True)     # kept for SPLICER_PRINT_START
            if 'error' in prep:
                return [prep['error']]
            missing = self.core.cal_missing() if prep.get('uses_p3') else None
            return [missing] if missing else []
        try:
            errors = await asyncio.get_running_loop().run_in_executor(None, check)
        except Exception as e:
            logging.info('p3_link: verify %s: %s', path, e)
            return
        logging.info('p3_link: file check %s: %s (print %s)', filename, errors or 'ok', self.print_state)
        if errors and self.print_state in ('printing', 'paused') and self.pr.get('filename') == filename:
            await self._fail_print(errors)
    async def _run(self, func, *args):
        try:
            func(*args)
        except Exception as e:
            self.core.msgs.append('P3: %s' % (e,))
        await self._flush()
    # ---- remote methods (macros)
    async def _rm_print_start(self):
        # the P3 cannot take the print (file checks, plan, P3 busy): error on the console and cancel, instead of
        # the macro's pause waiting for a load that never comes
        # the file name straight from Klipper: SPLICER_PRINT_START runs at the very start of the file, before the
        # print_stats update with the new name has reached us (the last one may still name the previous print)
        try:
            q = await self.klippy_apis.query_objects({'print_stats': ['filename']})
            fn = (q.get('print_stats') or {}).get('filename')
            if fn:
                self.pr['filename'] = fn
        except Exception:
            logging.exception('p3_link: print_stats query')
        if not self.pr.get('filename'):
            await self._fail_print(['P3: the printer reports no print file'], running=True)
            return
        path = self._gcode_path(self.pr.get('filename'))
        try:
            # the plan in a thread: seconds on a Pi 3, the loop keeps the websockets alive
            prep = await asyncio.get_running_loop().run_in_executor(None, lambda: self.core.prepare(path, report=True))
            self.core.on_print_start(path, time.monotonic(), prep)
        except Exception as e:
            await self._flush()
            # the macro pauses right after this call; the cancel runs after it (print_state may still be the
            # previous print's 'cancelled' this early)
            await self._fail_print([str(e)], running=True)
            return
        await self._flush()
    async def _rm_tool(self, tool=0, e=0.):
        await self._run(self.core.on_tool, int(tool), float(e))
    async def _rm_print_end(self):
        await self._run(self.core.on_print_end)
    async def _rm_calibrate(self, a=1, b=2):
        await self._run(self.core.cmd_calibrate, int(a), int(b))
    async def _rm_push(self, length=50.):
        await self._run(self.core.cmd_push, float(length))
    async def _rm_feed(self, length=20.):
        await self._run(self.core.cmd_feed, float(length))
    async def _rm_color_seen(self):
        await self._run(self.core.cmd_color_seen)
    async def _rm_load_retry(self):
        await self._run(self.core.cmd_load_retry)
    async def _rm_unload(self):
        await self._run(self.core.cmd_unload)
    async def _rm_swap(self, input=0, action=''):
        await self._run(self.core.cmd_swap, int(input or 0), str(action or '').lower())
    async def _rm_status(self):
        st = self.core.status()
        j = self.p3_status
        await self._respond('P3 link: %s, P3 %s (%s), connected %s, calibrated %s, speed %d %%%s' % (
            st['state'], j.get('state', '-'), j.get('message', ''), self.ws is not None, st['calibrated'],
            round(100 * st['factor']), (', paused: ' + st['reason']) if st['paused_by_p3'] else ''))
    async def _ep_status(self, web_request):
        return {'link': self.core.status(), 'connected': self.ws is not None, 'host': self.host,
                'p3_job': self.p3_status}

def load_component(config):
    return P3Link(config)
