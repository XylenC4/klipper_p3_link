# Smoke test of the Moonraker component p3_link with a stub Moonraker around it and a fake P3 Moonraker
# (tornado WebSocket server, JSON-RPC). Needs tornado.  usage: python3 tests/test_component.py
import asyncio, json, os, sys, tempfile
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'moonraker', 'components'))
sys.path.insert(0, os.path.join(HERE, '..', 'sim'))
import tornado.web, tornado.websocket
import p3_link
from gcodegen import generate

class FakeP3(tornado.websocket.WebSocketHandler):
    scripts = []; conns = []; refuse = None; status = {'state': 'idle', 'path_cal_id': 'p1', 'capabilities': {'max_rate': 2.2, 'min_segment': 80.}}
    def open(self): FakeP3.conns.append(self)
    def on_close(self):
        if self in FakeP3.conns: FakeP3.conns.remove(self)
    def on_message(self, msg):
        d = json.loads(msg)
        if d['method'] == 'printer.objects.subscribe':
            self.write_message(json.dumps({'jsonrpc': '2.0', 'id': d['id'], 'result': {'status': {'p3_job': dict(FakeP3.status)}}}))
        elif d['method'] == 'printer.objects.query':
            # the P3 Klipper's eventtime: its clock runs 1000 s ahead of this host's
            import time
            self.write_message(json.dumps({'jsonrpc': '2.0', 'id': d['id'], 'result': {
                'eventtime': time.monotonic() + 1000., 'status': {'webhooks': {'state': 'ready'}}}}))
        elif d['method'] == 'printer.gcode.script':
            s = d['params']['script']; FakeP3.scripts.append(s)
            if s.startswith('JOB_BAD') or (FakeP3.refuse and s.startswith('JOB_START')):
                self.write_message(json.dumps({'jsonrpc': '2.0', 'id': d['id'], 'error': {'code': 400, 'message': FakeP3.refuse if s.startswith('JOB_START') else 'nope'}}))
            else:
                self.write_message(json.dumps({'jsonrpc': '2.0', 'id': d['id'], 'result': 'ok'}))
    @classmethod
    def notify(cls, st):
        cls.status.update(st)
        for c in cls.conns:
            c.write_message(json.dumps({'jsonrpc': '2.0', 'method': 'notify_status_update', 'params': [{'p3_job': st}, 0]}))

class Loop:
    def create_task(self, c): return asyncio.ensure_future(c)
class Klippy:
    def __init__(s): s.gcode = []; s.file = None          # file: print_stats.filename on a query
    async def subscribe_objects(s, o): return {'print_stats': {'state': 'printing', 'filename': 'a.gcode'},
                                               'toolhead': {'position': [0, 0, 0, 10.]}, 'motion_report': {'live_position': [0, 0, 0, 10.]},
                                               'extruder': {'temperature': 205.3, 'target': 210., 'can_extrude': True}}
    async def query_objects(s, o):
        if 'print_stats' in o:
            return {'print_stats': {'filename': s.file}} if s.file else {}
        return {'configfile': {'settings': {'extruder': {'min_extrude_temp': 180.}}}}
    gate = None                                           # an Event: Klipper is busy with a long macro until it is set
    async def run_gcode(s, g):
        if s.gate is not None: await s.gate.wait()
        s.gcode.append(g)
class DB:
    def __init__(s): s.items = {}
    def register_local_namespace(s, n): pass
    async def get_item(s, ns, k, d=None): return s.items.get((ns, k), d)
    def insert_item(s, ns, k, v): s.items[(ns, k)] = v
class Server:
    def __init__(s, gdir):
        s.h = {}; s.rm = {}; s.ep = {}; s.k = Klippy(); s.db = DB(); s.gdir = gdir; s.console = []
    def send_event(s, e, *a):
        if e == 'server:gcode_response': s.console.append(a[0])
    def get_event_loop(s): return Loop()
    def lookup_component(s, n):
        return {'klippy_apis': s.k, 'database': s.db,
                'file_manager': type('FM', (), {'get_directory': lambda self, r='gcodes': s.gdir})()}[n]
    def register_event_handler(s, e, f): s.h[e] = f
    def register_remote_method(s, n, f): s.rm[n] = f
    def register_endpoint(s, u, t, f): s.ep[u] = f
class Cfg:
    def __init__(s, server, v): s.server = server; s.v = v
    def get_server(s): return s.server
    def get(s, k, d=None): return s.v.get(k, d)
    def getint(s, k, d=None): return int(s.v.get(k, d))
    def getfloat(s, k, d=None): return float(s.v.get(k, d))

async def wait(cond, t=5.):
    for _ in range(int(t / 0.05)):
        if cond(): return
        await asyncio.sleep(0.05)
    raise AssertionError('timeout')

async def main():
    app = tornado.web.Application([(r'/websocket', FakeP3)])
    srv = app.listen(0, '127.0.0.1')
    port = list(srv._sockets.values())[0].getsockname()[1]
    gdir = tempfile.mkdtemp()
    lines, truth = generate([[0], [0, 1], [1]], layers=10)
    open(os.path.join(gdir, 'a.gcode'), 'w').write('\n'.join(lines))
    server = Server(gdir)
    server.db.items[('p3_link', 'calibration')] = {'path': 1450., 'to_extruder': 1350., 'path_cal_id': 'p1'}
    comp = p3_link.load_component(Cfg(server, {'host': 'localhost', 'port': port, 'reconnect_delay': 0.3}))
    await comp.component_init()
    await server.h['server:klippy_ready']()
    await wait(lambda: comp.ws is not None and FakeP3.conns)
    assert comp.core.calibrated()
    assert not any('SPLICER_PRINT_END' in g for g in server.k.gcode), server.k.gcode   # no end retraction
    # print start: plan + JOB_START with LOAD_OUT from the stored calibration. The status update still names the
    # previous print (or nothing after a restart): the file name comes from a query to Klipper
    comp.pr['filename'] = 'old.gcode'; server.k.file = 'a.gcode'
    await server.rm['p3_print_start']()
    assert comp.pr['filename'] == 'a.gcode', comp.pr['filename']
    server.k.file = None
    await wait(lambda: any(s.startswith('JOB_START') for s in FakeP3.scripts))
    assert any(s.startswith('JOB_ADD_SEGMENTS') for s in FakeP3.scripts)
    js = [s for s in FakeP3.scripts if s.startswith('JOB_START')][0]
    assert 'LOAD_OUT=1340.0' in js and 'NAME=a.gcode' in js and 'MATERIALS=' in js, js
    assert 'END_OUT=150.0' in js, js                # gears->nozzle 1450 - 1350 + end_margin 50
    print('  print start ->', js)
    # the P3 waits for loading: the printer gets the load moves (relative, state saved)
    FakeP3.notify({'state': 'loading', 'encoder': 1353., 'usable_level': 90., 'busy_s': 0.})
    await wait(lambda: any(g.startswith('G1 E') for g in server.k.gcode))
    assert 'SAVE_GCODE_STATE NAME=P3_HOST' in server.k.gcode and 'M83' in server.k.gcode
    print('  loading ->', [g for g in server.k.gcode if g.startswith(('SAVE', 'M83', 'G1'))][:3])
    # clock offset from the status queries (P3 clock 1000 s ahead), position reports stamped
    await wait(lambda: comp.core.clock_offset() is not None)
    off, rtt = comp.core.clock_offset()
    assert abs(off - 1000.) < 0.05 and rtt < 0.1, (off, rtt)
    comp._status_update({'motion_report': {'live_position': [0., 0., 0., 12.5]}})
    assert comp.core.hist and comp.core.hist[-1][1] == 12.5
    print('  clock offset %.4f s (round trip %.1f ms)' % (off, 1000 * rtt))
    # no recent extruder move: Klipper reports live E 0, the link keeps the last position
    comp._status_update({'toolhead': {'position': [0., 0., 0., 12.5]}, 'motion_report': {'live_position': [0., 0., 0., 0.]}})
    assert comp.pr['live_e'] == 12.5 and comp.core.hist[-1][1] == 12.5, comp.pr['live_e']
    # nozzle data for the temperature checks
    assert comp.pr.get('min_extrude') == 180. and comp.pr.get('target') == 210. and comp.pr.get('temp') == 205.3, comp.pr
    # a refused P3 command shows up as a message on the printer
    comp.core.out_p3.append('JOB_BAD X=1')
    await wait(lambda: any('refused JOB_BAD' in g for g in server.k.gcode))
    # status endpoint and the status remote method
    st = await server.ep['/server/p3/status'](None)
    assert st['connected'] and st['link']['state'] == 'loading', st
    await server.rm['p3_status']()
    assert any('P3 link: loading' in g for g in server.k.gcode)
    # the P3 restarts: the link reconnects and subscribes again
    n = len(FakeP3.conns)
    for c in list(FakeP3.conns): c.close()
    await wait(lambda: comp.ws is None)
    await wait(lambda: comp.ws is not None and FakeP3.conns, 5.)
    print('  reconnected after the P3 closed the connection')
    # the P3's Klipper restarts: the link drops its status and subscribes again for the full one
    for c in FakeP3.conns:
        c.write_message(json.dumps({'jsonrpc': '2.0', 'method': 'notify_klippy_disconnected'}))
    FakeP3.status['capabilities'] = dict(FakeP3.status['capabilities'], first_min=142.2)
    for c in FakeP3.conns:
        c.write_message(json.dumps({'jsonrpc': '2.0', 'method': 'notify_klippy_ready'}))
    await wait(lambda: (comp.p3_status.get('capabilities') or {}).get('first_min') == 142.2)
    print('  P3 Klipper restart -> full status again')
    # a long macro holds the printer's answers back: JOB_SYNC to the P3 goes on, the queued
    # commands follow in order, only the newest of several speeds
    comp.core.state, comp.core.e0 = 'printing', 0.
    server.k.gcode.clear(); server.k.gate = asyncio.Event()
    comp.core.out_printer += ['M117 first', 'M220 S50', 'M220 S70', 'M117 last']
    await asyncio.sleep(0.6)
    n = len([s for s in FakeP3.scripts if s.startswith('JOB_SYNC')])
    await wait(lambda: len([s for s in FakeP3.scripts if s.startswith('JOB_SYNC')]) >= n + 3)
    assert server.k.gcode == [], server.k.gcode
    server.k.gate.set()
    await wait(lambda: 'M117 last' in server.k.gcode)
    server.k.gate = None
    got = [g for g in server.k.gcode if g.startswith('M117')]
    assert got == ['M117 first', 'M117 last'] and 'M220 S50' not in server.k.gcode, server.k.gcode
    print('  printer busy with a long macro -> JOB_SYNC goes on')
    # cancel on the printer -> JOB_END
    comp._status_update({'print_stats': {'state': 'cancelled'}})
    await comp._flush()
    assert 'JOB_END' in FakeP3.scripts[-1] or any(s == 'JOB_END' for s in FakeP3.scripts[-3:]), FakeP3.scripts[-3:]
    # file checks: first colour change too early for the P3 -> red error on the console + CANCEL_PRINT
    bad = ['SPLICER_PRINT_START', 'M190 S60', 'M109 S210', 'M83', 'T0', 'G1 X1 E60', 'T1', 'G1 X2 E400']
    open(os.path.join(gdir, 'bad.gcode'), 'w').write('\n'.join(bad))
    server.k.gcode.clear()
    comp._status_update({'print_stats': {'state': 'standby'}})
    comp._status_update({'print_stats': {'state': 'printing', 'filename': 'bad.gcode'}})
    await wait(lambda: 'CANCEL_PRINT' in server.k.gcode)
    errs = [g for g in server.console if g.startswith('!! ')]
    assert any('comes too early' in g for g in errs) and any('print cancelled' in g for g in errs), errs
    print('  bad start G-code at print start ->', errs[0][:90], '... + CANCEL_PRINT')
    # the same from the macro (a print that got past the first check): error + cancel instead of a pause
    server.k.gcode.clear(); server.console.clear()
    comp.core.state = 'idle'
    comp.core.p3 = {'state': 'idle', 'path_cal_id': 'p1', 'capabilities': {'first_min': 142.2}}
    comp.print_state = 'cancelled'      # print_stats not updated yet (the macro runs right at the start)
    await server.rm['p3_print_start']()
    assert 'CANCEL_PRINT' in server.k.gcode and any('comes too early' in g for g in server.console), \
        (server.k.gcode, server.console)
    # the print completes (end G-code without SPLICER_PRINT_END): the component ends the P3 job itself
    ended = []
    orig_end = comp.core.on_print_end
    comp.core.on_print_end = lambda: ended.append(1)
    comp.print_state = 'printing'
    comp._status_update({'print_stats': {'state': 'complete'}})
    comp._status_update({'print_stats': {'state': 'complete'}})
    comp.core.on_print_end = orig_end
    assert ended == [1], ended
    print('  print complete -> on_print_end once')
    # no marker in a multi-colour file
    open(os.path.join(gdir, 'nomark.gcode'), 'w').write('\n'.join(['M109 S210', 'T0', 'G1 X1 E5', 'T1', 'G1 X2 E5']))
    server.k.gcode.clear(); server.console.clear()
    comp._status_update({'print_stats': {'state': 'complete'}})
    comp._status_update({'print_stats': {'state': 'printing', 'filename': 'nomark.gcode'}})
    await wait(lambda: 'CANCEL_PRINT' in server.k.gcode)
    assert any('no SPLICER_PRINT_START' in g for g in server.console), server.console
    print('  multi-colour file without SPLICER_PRINT_START -> cancelled')
    # first colour change too early for the P3 (first piece < first_min): cuboid size, cancelled at print start
    early = ['M109 S210', 'SPLICER_PRINT_START', 'M83', 'T0', 'G1 X1 E60', 'T1', 'G1 X2 E400',
             '; filament_diameter = 1.75,1.75', '; first_layer_height = 0.2']
    open(os.path.join(gdir, 'early.gcode'), 'w').write('\n'.join(early))
    comp.core.p3 = {'state': 'idle', 'path_cal_id': 'p1', 'capabilities': {'first_min': 142.2}}
    server.k.gcode.clear(); server.console.clear()
    comp._status_update({'print_stats': {'state': 'cancelled'}})
    comp._status_update({'print_stats': {'state': 'printing', 'filename': 'early.gcode'}})
    await wait(lambda: 'CANCEL_PRINT' in server.k.gcode)
    msg = [g for g in server.console if 'cuboid' in g]
    assert msg and 'in filament 1 (T0, P3 input 1)' in msg[0] and '0.20 mm high' in msg[0], server.console
    print('  first piece too short ->', msg[0][3:110], '...')
    # the early file check: no link calibration since the last path calibration -> cancelled, for P3 files only
    comp.core.p3 = {'state': 'idle', 'path_cal_id': 'p2'}
    comp.core.state = 'idle'
    open(os.path.join(gdir, 'plain.gcode'), 'w').write('\n'.join(['M109 S210', 'G1 X1 E5']))
    for fn, refused in (('plain.gcode', False), ('a.gcode', True)):
        server.k.gcode.clear(); server.console.clear()
        comp._status_update({'print_stats': {'state': 'printing', 'filename': fn}})
        if refused:
            await wait(lambda: 'CANCEL_PRINT' in server.k.gcode)
        else:
            await asyncio.sleep(0.5)
        assert ('CANCEL_PRINT' in server.k.gcode) == refused, (fn, server.k.gcode)
        assert any('link is not calibrated' in g for g in server.console) == refused, (fn, server.console)
        comp._status_update({'print_stats': {'state': 'cancelled'}})
    comp.core.out_p3.clear(); comp.core.state = 'idle'
    print('  link not calibrated since the path calibration -> cancelled; a file without the P3 prints')
    # the P3 refuses JOB_START: error + cancel instead of a pause that never ends
    comp.core.p3 = {'state': 'idle', 'path_cal_id': 'p1'}
    comp.core.state = 'idle'
    server.k.gcode.clear(); server.console.clear()
    comp._status_update({'print_stats': {'state': 'printing', 'filename': 'a.gcode'}})
    comp.core.out_p3.append('JOB_BAD_START')
    comp.core.plan = None
    await comp._flush()
    assert 'CANCEL_PRINT' not in server.k.gcode            # only JOB_START refusals cancel
    comp.core.out_p3.append('JOB_START X=1')
    FakeP3.refuse = 'JOB_START: first segment too short: 100 mm of string, at least 142'
    await comp._flush()
    await wait(lambda: 'CANCEL_PRINT' in server.k.gcode)
    assert any('refused the job' in g for g in server.console), server.console
    FakeP3.refuse = None
    print('  P3 refused JOB_START -> cancelled')
    await comp.close()
    print('component test OK')

asyncio.run(main())
