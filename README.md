# Klipper P3 host link (printer side)

Printer-side plugin that drives a **P3 filament splicer** running
[klipper_p3_CM3](https://github.com/XylenC4/klipper_p3_CM3). The printer's Klipper/Moonraker reads the print
file, tells the P3 which filament lengths to splice from which input, and keeps both machines in step while
the print runs.

> **Status: work in progress, tested in simulation only** (no real printer + P3 run yet). Not affiliated
> with or endorsed by the maker of the device.

## Repositories

| Repository | Runs on | Content |
|---|---|---|
| [klipper_p3_CM3](https://github.com/XylenC4/klipper_p3_CM3) | P3 (its CM3) | P3 hardware modules, screen, MCU tools; gets the new `p3_job` module (see below) |
| **klipper_p3_link** (this one) | printer host | Moonraker component (link to the P3), Klipper extra (tools, pause, UI), G-code planner, simulation |
| [XylenC4/klipper `p3-mcu`](https://github.com/XylenC4/klipper/tree/p3-mcu) | P3 MCU | MCU firmware overlay |

| Path | Content |
|---|---|
| `moonraker/components/p3_link/` | Moonraker component (symlinked into Moonraker): `__init__.py` connection to the P3, printer status, remote methods; `core.py` state machine without I/O; `planner.py` splice plan from the G-code file |
| `config/p3_host.cfg` | Klipper macros: `SPLICER_PRINT_START`, `SPLICER_PRINT_END`, `T0`-`T7`, `SPLICER_CALIBRATE`, `SPLICER_PUSH`, `SPLICER_FEED`, `SPLICER_COLOR_SEEN`, `SPLICER_LOADED`, `SPLICER_UNLOAD`, `SPLICER_STATUS` |
| `tools/install.sh` | links the component and the macros |
| `sim/` | simulation: `p3world.py` (the real P3 modules of klipper_p3_CM3 on a simulated filament path, buffer, encoder with errors), `sim_e2e.py` (printer playing G-code + this component's core + the P3), `gcodegen.py` (synthetic slicer output) |
| `tests/` | `test_planner.py`, `test_component.py` (component against a fake P3 Moonraker over WebSocket; needs tornado) |

License GPLv3.

The printer side has no Klipper extra (the first design had one): the macros pass the commanded extruder
position at each tool change (`printer.toolhead.position.e`), which is all the link needs from Klipper besides
the subscribed status.

## 1. Split of responsibilities

- **The P3 keeps control of its own hardware.** Heater limits, cutter, cam, drives and buffer logic stay in
  the P3's Klipper. The printer never drives P3 hardware directly (the P3 is *not* an extra MCU of the
  printer).
- **The printer plans and synchronises.** It knows the G-code and the exact extruder position; the P3 knows
  how much filament it has produced and how much has left it (encoder).

## 2. Transport

- **Moonraker ↔ Moonraker over WebSocket** (JSON-RPC). The printer sends G-code commands to the P3
  (`printer.gcode.script`) and subscribes to the P3's `p3_job` status object. No custom server on the P3.
- **Moonraker component on the printer** (`p3_link`, asyncio): connection, reconnects, heartbeat, plan
  upload, sync messages.
- **Klipper macros on the printer** (`config/p3_host.cfg`): `SPLICER_PRINT_START`, `SPLICER_PRINT_END`, `T0`–`T7`
  (report the commanded E at each tool change), calibration commands; they call the component's remote methods.
- **P3 address:** mDNS name (e.g. `p3.local`) **or** a fixed IP in the config; the name is resolved again
  on every reconnect, so a new DHCP address does not break the link.
- Moonraker API key / trusted clients on the P3.

```ini
[p3_link]
host: p3.local          # or 192.168.x.y
port: 80
# api_key: ...
```

## 3. Splice plan from the G-code

- At print start the printer plugin **parses the whole G-code file** (virtual_sdcard); no slicer
  post-processor.
- Output: list of segments `(input, length_mm, material)`, plus the transition (purge) windows.
- The parser handles absolute/relative E (`M82`/`M83`), `G92 E`, retractions, firmware retract
  (`G10`/`G11`), tool changes `Tn`, purge tower moves.
- The plan is sent in chunks (next N segments) rather than all at once.
- Tool → input mapping and material per input are configurable (printer config / Mainsail).
- **Pre-flight check:** every input used by the plan is loaded on the P3; every segment can be produced in
  time (see 5).
- **File check at print start** (before the printer heats): errors go to the console in red
  (red on the console) and the print is cancelled: a file with two or more tools but no `SPLICER_PRINT_START`
  (it would print in one colour), or a first colour change too early for the P3 (with the size of a one-layer
  cuboid that fixes it). Extrusion before
  `SPLICER_PRINT_START` is a warning only. The message and the cancel come after the G-code line running at
  that moment (Klipper finishes a running `M190`/`M109` wait first). Any error when `SPLICER_PRINT_START`
  hands the print to the P3 cancels it too (instead of leaving it paused).

## 4. Synchronisation: calibration on the buffer MIN sensor

- **Consumed** length = printer extruder E position (in real mm). **Produced/delivered** length = P3
  encoder + drive steps.
- **Reference points come from the buffer MIN sensor.** Every `calibration_interval` mm of E the P3 stops
  feeding and the printer empties the buffer; the moment buffer_min presses is the reference (printer E,
  drive-counted string). The P3 drives stand still, so retractions only move the loop and do not shift the
  reference. On the real machine retractions disturbed MAX calibrations; the simulation does not show a
  clear winner (2 mm retractions every 15 mm: last joints within 0.4 mm on MIN
  with exact E, 1.4 mm on MAX).
- **Exact printer E for every reference (`JOB_REF`).** The P3 lists each reference with the time it was
  taken on its own clock (`ref_pending`). This host keeps the printer's position reports (Moonraker
  `motion_report`, every 0.25 s) with its own time, measures the clock offset to the P3 (status queries every
  2 s, the fastest round trip of the last 2 minutes counts) and answers with the printer's E at that moment.
  Without it the P3 estimates E from the `JOB_SYNC` samples, which arrive with the network delay (simulated
  25–150 ms one way: E error 0.5 mm mean, 0.9 max; with `JOB_REF` 0.03 / 0.07 mm; 100–400 ms: 1.2 / 2.1 mm
  against 0.08 / 0.26 mm). `JOB_SYNC` also carries `T=` (when E was read, on the P3's clock).
- **Plan end.** After the last joint the P3 keeps only the rest of the print plus `end_reserve` (40 mm) in
  the buffer (less waste when it cuts off at the end).
- **Only when no splice is near.** An emptied buffer right before a splice stalls the print (the printer
  goes on at minimum speed against the stopped P3). A MIN calibration starts only if the string up to the
  next cut covers a full refill (min → max) at the printer's **peak rate of the last minute** (a purge tower
  after slow perimeters) plus `calibration_clearance`; this is re-checked while the buffer drains and the
  calibration is cancelled (refill at once) when it no longer holds. While it runs the P3 reports the
  buffer as full to the printer (no slow-down for a calibration it can recover from).
- Prints with many short segments leave no room for MIN calibrations: the scale then comes from the
  **first start calibration** (the printer extrudes slowly while the P3 takes MIN references, no splice
  follows) and from earlier prints (stored by the host, `JOB_START SCALE=`).
- Each reference records the pair (printer consumed E, P3 outlet length). A fit over the pairs (with a prior
  on the start scale) gives the **scale** (P3 mm per printer E); the remaining joints are cut with it.
- buffer_max references are still available (`calibration_sensor: max` in `[p3_job]`).
- Outliers (residual > N mm, e.g. slip) are rejected and reported.

## 5. Flow control and feed-rate limit

- The P3 publishes its **capabilities** in its status: max outgoing speed, splice cycle time (heat +
  compression + cooling + moves), usable buffer length.
- The planner computes the average rate the P3 can deliver per segment:
  `segment_length / (splice_cycle + segment_length / v_out)` and compares it with the E rate the G-code needs.
- **Feed rate is limited to the P3's configured capabilities.** Klipper cannot cap the E rate of print moves
  directly, so the plugin sets `M220` ahead of time from the parsed E rate.
- Before the print: warning for segments too short / too fast, with the speed factor they would need.
- **Margin** (seconds the printer can go on): while the P3 splices its drive stands, so the margin is
  usable buffer / printer rate − splice time left. Between splices the P3 refills at its feed speed (15 mm/s,
  far above a print's filament rate): no limit then. (A margin over the whole print slowed it down for nothing:
  94 mm of buffer last only 27 s at 3.5 mm/s.)
- **The file's own M220:** slicers reset the speed with `M220 S100` at every tool change (PrusaSlicer's wipe
  tower). A speed factor the host did not send is taken back to the host's own when it is 100 %; any other
  value counts as the user's.
- **P3 falls behind:** first **slow down** (M220 step by step down to a floor), then **PAUSE** if the margin
  still runs out. **Resume automatically** once the margin is back (with hysteresis); P3 *errors* need a
  manual resume.

## 6. P3 side: `p3_job` module (in klipper_p3_CM3)

- State machine: `idle → loading → running → paused → finishing → done | error`.
- Commands: `JOB_START`, `JOB_ADD_SEGMENTS`, `JOB_SYNC E=… [T=…]`, `JOB_REF ID=… E=…`, `JOB_PAUSE`, `JOB_RESUME`,
  `JOB_ABORT`, `JOB_END`.
- Status object: state, segment index, produced / ready mm, current input, buffer reference log (MIN or MAX), capabilities,
  last error, splice count.
- **Splice settings per material pair** (A → B: heat, compression, cooling), taken from the splice tuning
  wizard and stored on the P3.
- Job counters via the existing usage journal (`p3_usage`).

## 7. Loading, start, end, errors

### First start-up (manual, once per printer)
On the P3 screen: Menu -> *Printer link calibration* (the printer host carries out the printer actions; they
are requests in the P3 status, `JOB_REQUEST`, answered on the screen):
1. **Filament type** of both inputs (PLA 210 / PETG 240 / ABS 250 / ASA 255; nozzle temperature of step 6,
   material pair of step 2) and the two inputs (clearly different colours).
2. **Splice settings** for that material pair (heat / compression / cooling offsets, `JOB_SPLICE_SETTINGS`).
3. **Tube length** P3 -> extruder (estimate).
4. The P3 splices the colour change and **pushes the filament to 50 mm before the tube end**.
5. **To the extruder gears** by hand: P3 push / back (back retracts until the encoder sees the tip move: the
   buffer loop shortens first). *Grab test*: the extruder moves -1 / +1 mm (FORCE_MOVE when the nozzle is cold,
   `[force_move]` in p3_host.cfg) and the screen shows what the encoder saw; then *Gripped* -> **offset 1: P3
   outlet -> extruder** with the first extrusion.
6. **Heat the nozzle** (button), extrude to the nozzle (-10 / -2 / +2 / +10 / +50; 3 mm (`feed_keep`) always
   stay in the gears). The P3 keeps the buffer 30 mm below full meanwhile (`load_reserve`, both ways: it
   takes back what -10 / -2 push into it; only once gripped: with a free tip a refill would push the tip out).
7. **Colour changed** when the colour changes from input A to input B at the nozzle (the joint; the screen
   shows how far it is past the P3 encoder) -> **offset 2: extruder -> nozzle**. Then the **scale**: the printer extrudes slowly (3
   mm/s, 500 ... 900 mm) while the P3 takes buffer_min references; the P3 cuts the filament off (no retraction). Offsets
   and scale are saved (Moonraker database).
From the printer console instead: `SPLICER_CALIBRATE A=1 B=2 [TEMP=210]` (cold nozzle without TEMP: a Mainsail
prompt asks for the temperature), `SPLICER_PUSH LENGTH=` (negative: back), `SPLICER_FEED LENGTH=` (negative:
back), `SPLICER_COLOR_SEEN`.

### Later prints (automatic)
1. The P3 pushes offset 1 plus a few mm; the extruder pulls slowly until the encoder confirms the grab. If it
   does not grab (tip a few mm short, encoder error), the P3 pushes 10 mm further and the extruder tries again
   (twice).
2. The filament is fed **up to the nozzle** (offset 2): the extruder pulls 5 mm short of it, then corrects
   with the P3 encoder until the tip is exactly there (up to 3 small moves, each read from a P3 status sent
   after the move ended). Joints the P3 cut before loading assume exactly that position; the print **starts
   automatically**.
3. If the grab is not confirmed in time → falls back to the manual load.

### Buffer while printing
- **Never full.** The P3 refills up to `full_margin` (10 mm) below the buffer_max sensor, the last 30 mm
  slowly (the drive runs on about 0.7 s past the sensor). Before a cut it waits until the splice's push
  (align + post-splice moves, about 75 mm into the buffer) fits under that level: the printer slows down then
  but is never paused (it has to use filament for the room); during the splice the host may pause it. The
  level estimate is reset by the sensors (buffer_max pressed: at least 114 mm).
- Costs throughput: through a splice the printer has about 100 mm (before: up to about 190 mm, overfilling the
  buffer by up to 40 mm when the printer stood). Sim print at 45 mm/s with short segments: 16 pauses instead
  of 1, no starvation, no overfill (at most 118 of 121 mm).

### End of print
- **No retraction.** The P3 makes a last cut past the plan while the print runs and pushes the cut piece out as
  the buffer has room; after the print it is idle and the rest is pulled out at the printer. How far past the
  plan: with a calibration the host sends `END_OUT` = gears → nozzle (path − to_extruder) + `end_margin` (50 mm),
  so the extruder still grips the tail when the print ends (a direct drive with 143 mm gears → nozzle lost the
  last ~40 mm with the P3's fixed 100 mm); without one the P3's own `end_out` (100 mm). After a calibration (no last cut, the scale step runs past its plan) the printer purges 160 mm
  slowly while the P3 cuts and pushes the piece out. After a cancel `SPLICER_UNLOAD` cuts at once
  (`JOB_CUTOFF`); with the printer standing the piece stays in the P3's drive and follows when the rest is
  pulled out at the printer (the input is then parked by the next job's homing).

### Errors and link loss
- The print stops before it started (cancelled, or failed right at the start, while the P3 prepares or waits to
  load) → the P3 keeps its job; a dialog asks to restart the print or cancel (`SPLICER_UNLOAD`: the P3 job ends,
  the filament is cut off). The same print started again (same `JOB_START` parameters and segments) goes on with
  the prepared job; another print is refused until the P3 job is cancelled.
- The P3 is ready to load but the hotend is too cold for extrusion → a dialog: heat up again or cancel the print.
- Cut-off while the printer holds the filament and the buffer has no room for the whole cut piece → the input is
  parked, then a dialog (and a button on the P3 screen): unclamp the filament tube at the P3, then `SPLICER_PUSH`
  (P3: `JOB_PUSH_OUT`) pushes the piece out completely.
- P3 error (splice failed, cutter, input runout, encoder mismatch) → the print is cancelled, the reason in red
  on the console (`on_p3_error: pause` keeps it paused instead).
- Printer pause / cancel → P3 pause / abort; a running splice finishes or stops safely, heater off.
- **Heartbeat** both ways: link lost → printer pauses after a timeout; the P3 idles safely (nothing heating).

## 8. User interface

- **Printer (Mainsail):** P3 status panel (macro variables / `action:prompt`), tool → input mapping,
  material/colour per input, pre-flight result, first start-up wizard.
- **P3 screen** (`p3-screen` in klipper_p3_CM3):
  - where it is in the print: segment *i/N*, current input (colour/material), next splice in *X* mm,
    print %, margin, pause reason;
  - a **small mixed XY plot**: x = printer consumed E; continuous line = printer calibration (E vs encoder,
    deviation), markers = buffer references (MIN sensor) with their fitted line.

## 9. Not planned for now

- Offline / plan-file mode without a printer link.

## 10. Testing

1. **Simulation: fake printer + fake P3**
   - Fake P3 speaks the `p3_job` protocol over a Moonraker-like WebSocket, with a physical model: drive
     steps, **encoder with configurable variations** (scale error, noise, slip bursts, slowly drifting
     offset), buffer with MAX/MIN switches and hysteresis, splice cycle time.
   - Fake printer plays a real G-code file at an adjustable time scale and streams E positions.
   - Checks: every joint inside its transition window, the MIN reference fit converges for each encoder variation,
     feed limit / slow-down / pause trigger correctly, reconnect and link loss.
2. **Real printer + real P3**, including the automatic load and unload.

## Order of work

1. `p3_job` state machine + status object on the P3 (klipper_p3_CM3).
2. Simulation (fake P3 + fake printer).
3. Printer-side link: Moonraker component, Klipper extra, sync, flow control.
4. G-code planner + pre-flight.
5. First start-up wizard, automatic load/unload, Mainsail + P3 screen UI.
6. Tests on the real printer + P3.

## Installation (printer host)

```bash
git clone https://github.com/XylenC4/klipper_p3_link.git ~/klipper_p3_link
~/klipper_p3_link/tools/install.sh
```

After an update of the component: `sudo systemctl restart moonraker`. A restart from Mainsail or
`/server/restart` only restarts Moonraker inside its running process and keeps the Python code it loaded
before, so the new code would not run.

moonraker.conf:

```ini
[p3_link]
host: p3.local          # or the P3's IP address
port: 80                # the P3's Moonraker (80 behind nginx, 7125 direct)
#tool_map: 0:1, 1:2     # tool -> P3 input (default T<n> -> input n+1)
#splice_offset: 0       # mm: joint later (+) / earlier (-) than the tool change
#end_margin: 50         # mm the tail is still in the extruder gears when the print ends
#auto_load: 1           # once calibrated: load to the nozzle and start the print by itself (0: manual load)
#hot_margin: 5          # C: extruder moves wait until the nozzle is this close to its target
```

printer.cfg: `[include p3_host.cfg]`. Slicer: `SPLICER_PRINT_START` anywhere in the start G-code (before any
extrusion; if the nozzle is not hot when the P3 is ready to load, the printer and the P3 screen ask to heat it), `SPLICER_PRINT_END` in the end G-code before the heaters go off; keep the tool changes `T<n>`.
Nozzle temperature: every extruder move of the link waits until the nozzle is within `hot_margin` of its
target, and nothing is extruded with a target below the printer's `min_extrude_temp` (`SPLICER_PRINT_START`
refuses then: heat in the start G-code before it; a load waits; the wizard shows why). Auto mode: with
`auto_load: 1` and a calibration done once, the printer loads by itself and the print starts by itself;
otherwise the load is manual (P3 screen wizard or `SPLICER_FEED`, then *Loaded* / `SPLICER_LOADED`).
First start: `SPLICER_CALIBRATE A=1 B=2` (see 7; with a cold nozzle Mainsail asks for a temperature (PLA /
PETG / ABS, `variable_temps`) or give `TEMP=210`: it heats while the P3 prepares; room for 300–900 mm of purged filament). The
calibration (offsets, scale) is kept in Moonraker's database (namespace `p3_link`).

## Simulation and tests

```bash
python3 tests/test_planner.py
python3 tests/test_core.py
python3 tests/test_component.py                      # needs tornado
P3_EXTRAS=~/klipper_p3_CM3/klippy/extras python3 -P sim/sim_e2e.py
P3_EXTRAS=~/klipper_p3_CM3/klippy/extras python3 -P sim/sim_file.py print.gcode --splice-offset 30
```

`sim_e2e.py` runs: the first start calibration on a printer that pulls 1 % more than its E (simulated user:
push, feed, sees the colour change a few mm late; scale measured on buffer_min: 1.0102 for 1.0100), a print
with an encoder error of +0.5 % (the first grab misses, the P3 pushes further) and a 25 mm purge in the start
macro that the file does not show (re-anchored at the first tool change), a second print (every joint at the
nozzle within 1.5 mm of their mean, which is the calibration's offset error plus the encoder slips while
loading), a cancel with splices in the path (purge, unload), a
P3 error (cutter jam: print cancelled) and a 20 s link loss (pause, automatic resume).

The link between this host and the P3 has a delay in the simulation (`LAT=0.025,0.15`: one way, uniform, plus
0.3 s spikes in 5 % of the messages; `LAT=0,0` without) and the two clocks are 7000 s apart. Every buffer
reference is compared with the printer's true E (`EXACT=0`: without `JOB_REF`, for comparison).

`sim_file.py` plays a real slicer file (SPLICER_PRINT_START after its first M109 and SPLICER_PRINT_END after the last
extrusion if it has none) after a simulated first start calibration, and reports the joints at the nozzle, the
print time against the file's own move time, the time per speed factor, the file's M220 lines and the buffer
references. A PrusaSlicer file with 4 colours and 15 tool changes (5048 mm): joints at -3.2 to -3.4 mm
(calibration offset and encoder slips while loading, no drift),
printing 1645 s for 1426 s of moves (the speed is limited while the P3 splices: 94 mm of usable buffer for a
43 s splice), 8 exact references. Its splice positions match P2PP's for the same file with `splice_offset: 30`
(P2PP's SPLICEOFFSET) up to 2 mm per tool change where PrusaSlicer retracts 2 mm before the tool change
without an unretract after it (P2PP does not count that retraction; this plan counts the net filament).

## License

GNU GPLv3, like Klipper (see `LICENSE`).
