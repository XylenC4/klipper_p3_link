# Klipper P3 host link (printer side)

Printer-side plugin that drives a **P3 filament splicer** running [klipper_p3_CM3](https://github.com/XylenC4/klipper_p3_CM3). The printer's Klipper/Moonraker reads the print
file, tells the P3 which filament lengths to splice from which input, and keeps both machines in step while
the print runs.

> **Status: work in progress, tested in simulation only** (no real printer + P3 run yet). Not affiliated
> with or endorsed by the maker of the device.

## Where things are

| Place | Runs on | Content |
|---|---|---|
| [klipper_p3_CM3](https://github.com/XylenC4/klipper_p3_CM3) | P3 (its CM3) | P3 hardware modules, screen, MCU tools, the `p3_job` module (see below) |
| **klipper_p3_link** (this repository) | printer host | Moonraker component (link to the P3), Klipper macros, G-code planner, simulation |
| [XylenC4/klipper `p3-mcu`](https://github.com/XylenC4/klipper/tree/p3-mcu) | P3 MCU | MCU firmware overlay |

| Path | Content |
|---|---|
| `moonraker/components/p3_link/` | Moonraker component (symlinked into Moonraker): `__init__.py` connection to the P3, printer status, remote methods; `core.py` state machine without I/O; `planner.py` splice plan from the G-code file |
| `config/p3_host.cfg` | Klipper macros: `SPLICER_PRINT_START`, `SPLICER_PRINT_END`, `T0`-`T7`, `SPLICER_CALIBRATE`, `SPLICER_PUSH`, `SPLICER_FEED`, `SPLICER_COLOR_SEEN`, `SPLICER_LOAD_RETRY`, `SPLICER_UNLOAD`, `SPLICER_SWAP`, `SPLICER_STATUS` |
| `tools/install.sh` | links the component and the macros |
| `tools/splice_offset_tool.html` | splice offset calibration: a page (open it in a browser, no server) that generates a single-layer test G-code: rows of pad, straight line with a tool change at a trial offset, pad; a scale in mm of filament under every line; reading: `splice_offset = current + row value - scale reading` |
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
  buffer as full to the printer (slower only just before the sensor).
- Prints with many short segments leave no room for a normal MIN calibration. The P3 then **forces** one at the
  latest every `calibration_force_interval` (3000 mm of E): it refills only up to `calibration_force_level` before
  the next cut, with the printer slowed meanwhile, and the splice runs on the low buffer with the printer slowed
  or paused as after any splice. Without it a 108 m print with 118–177 mm segments had no reference in 100 m and,
  with the scale drift measured on the real machine (0.911 → 0.918 over 22 m), joints up to 440 mm early; with it
  (30 forced references, +2 % print time) within 11 mm of their mean (`sim_file.py`, `DRIFT=`).
- **Encoder track.** Between the MIN references the P3's outlet encoder follows the string: every MIN reference
  measures the drive mm per encoder mm against an earlier one (same buffer level at both), which also corrects
  the P3's buffer level estimate, so an encoder that drifts does not drain the buffer. Its points move the
  joints' line (where the string is now), the slope stays the MIN references' (an encoder 1 % off by the end of
  the print: within 12.6 mm, `ENC_ERR=0,0.01`).
- The scale drifts along a spool, so the joints follow the fitted line where the print is, not the latest
  slope applied to the whole print from its start. The scale for the next print (`JOB_START SCALE=`) comes from
  a fit over the last MIN references (stored by the host).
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
- **Speed while the P3 splices:** the drive stands, the printer lives on the buffer. The P3 reports the filament rate
  (`rate_limit`, string mm/s) that brings the buffer down to `buffer_min` + `buffer_threshold` (5 mm, `[p3_job]`) and not
  further: it knows from its last splices when the cut piece (44 mm) and the post-splice moves (31 mm) are pushed in.
  The host turns it into `M220` with what the printer really took in the last seconds at 100 %. Before a cut the
  printer empties the buffer at full speed, slower only from `slow_lead` (4) s ahead. While the buffer is low after a
  splice: not faster than the refill. MIN calibration: full speed until shortly before the sensor, then
  `calibration_rate` (1.5 mm/s).
- **The file's own M220:** slicers reset the speed with `M220 S100` at every tool change (PrusaSlicer's wipe
  tower). A speed factor the host did not send is taken back to the host's own when it is 100 %; any other
  value counts as the user's.
- **P3 falls behind:** the speed goes down to `min_factor` (20 %), then **PAUSE** when the buffer is about to run
  empty (`rate_pause`). **Resume automatically** once the margin is back (with hysteresis); P3 *errors* need a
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
1. **Filament type** of both inputs (PLA 210 / PETG 240 / ABS 250 / ASA 255; nozzle temperature of step 5,
   material pair of step 2) and the two inputs (clearly different colours).
2. **Splice settings** for that material pair (heat / compression / cooling offsets, `JOB_SPLICE_SETTINGS`).
3. The P3 splices the colour change: the first piece is as short as it can splice (`first_min`, ~142 mm) + 5 mm
   (`cal_first_margin`). Then it feeds the tip **just out of its outlet** (`cal_load_out`, 100 mm past the encoder).
4. **To the extruder gears** by hand: P3 push / back, +200 and +100 for the tube (back retracts until the encoder
   sees the tip move: the buffer loop shortens first). *Grab test*: the extruder moves -1 / +1 mm (FORCE_MOVE when
   the nozzle is cold, `[force_move]` in p3_host.cfg) and the screen shows what the encoder saw; then *Gripped* ->
   **offset 1: P3 encoder -> extruder**.
5. **Length extruder -> nozzle**: set it, then *Heat and extrude* heats and extrudes by itself to `cal_margin` (10)
   mm before the point where the colour change is expected, in short moves checked on the P3 encoder. The P3 keeps
   the buffer 30 mm below full meanwhile (`load_reserve`, both ways; only once gripped: with a free tip a refill
   would push the tip out).
6. **Colour changed**: the bar shows the expected point +- `cal_margin`; by hand from there (-10 / -2 / +2 / +10 /
   +50; 3 mm (`feed_keep`) always stay in the gears), confirm when the colour changes from input A to input B at the nozzle (the joint; the screen
   shows how far it is past the P3 encoder) -> **offset 2: extruder -> nozzle**. Then the **scale**: the printer extrudes slowly (3
   mm/s, 500 ... 900 mm) while the P3 takes buffer_min references; the P3 cuts the filament off (no retraction). Offsets
   and scale are saved (Moonraker database).
Only the two lengths (tube or hotend changed): Menu -> *Extruder calibration*, with **one filament and no
splice**: pick the input and the tube estimate; the P3 feeds to 50 mm before the extruder; then steps 4 to 6
as above, with the filament tip itself at the gears and at the nozzle. The result (tube: P3 encoder ->
extruder; hotend: extruder -> nozzle) is shown next to the stored values and kept only with *Save*; the scale
stays.
Both calibrations end the same way: the P3 cuts off and asks to **unclamp the tube** at the P3 (screen or printer
dialog). Confirmed, it pushes the cut piece out; the printer extrudes 5 mm (`cal_unload_extrude`), retracts the
filament to 20 mm (`cal_unload_extra`) behind the extruder gears and switches the nozzle off. Not confirmed: no
retraction, only the nozzle off.
**Splice just before the extruder** : a splice pushes the string ~80 mm on. One that would
push the free tip past the gears is held back: the P3 feeds to the extruder, the printer takes the filament
(checked on the P3 encoder) and stands still, the P3 goes back to the cut position (stops with an
error when the encoder shows the filament coming out of the extruder) and splices once the buffer has room.
**Before a print** the link checks both calibrations and cancels the print with a red message if one is missing:
a path calibration that ran to its end and was applied, and link lengths measured since then. Applying another
path calibration gives the P3 a new `path_cal_id` ([p3_inputs], SAVE_CONFIG); the link then drops its stored
lengths (the scale stays as the start value). Files without `SPLICER_PRINT_START` are not checked.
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
  (align + post-splice moves, about 75 mm into the buffer) fits under that level: the printer goes on at full speed then
  and is never paused (it has to use filament for the room); during the splice the host may pause it. The
  level estimate is reset by the sensors (buffer_max pressed: at least 114 mm).
- Costs throughput: through a splice the printer has about 100 mm (before: up to about 190 mm, overfilling the
  buffer by up to 40 mm when the printer stood). Sim print at 45 mm/s with short segments: 16 pauses instead
  of 1, no starvation, no overfill (at most 118 of 121 mm).

### End of print
- **No retraction.** The P3 makes a last cut past the plan while the print runs and pushes the cut piece out as
  the buffer has room; after the print it is idle and the rest is pulled out at the printer. How far past the
  plan: with a calibration the host sends `END_OUT` = gears → nozzle (path − to_extruder) + `end_margin` (50 mm),
  so the extruder still grips the tail when the print ends (a direct drive with 143 mm gears → nozzle lost the
  last ~40 mm with the P3's fixed 100 mm); without one the P3's own `end_out` (100 mm). A calibration has no last cut (the scale
  step runs past its plan): the P3 cuts after it, see there. After a cancel `SPLICER_UNLOAD` cuts at once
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
- **Filament exchange** (a spool runs out at its presence switch on the P3, or an input's button is pressed on the
  P3 screen during the print, or `SPLICER_SWAP INPUT=n`): the P3 stops feeding, lets the printer make room and cuts
  (or makes a planned splice that is close first); then the print pauses (`pause_cmd` parks), the nozzle goes to
  `swap_standby_temp` (150 °C) with the part fan at `swap_fan_speed` until it is there, then the fan as before. A
  dialog follows the P3: eject the rest (the input's button or the dialog; failed: try again or "taken out by
  hand"), insert the new filament, load it (button or dialog). The nozzle heats back while the P3 loads and splices it
  (`M104`); once spliced on, `M109` waits for the rest and the print resumes by itself. A resume by hand before that pauses again. An input that does not feed is only
  ejected and loaded; its new filament is homed at its next splice.
  Default `swap_mode: slow`: when the feeding input runs out, the print does **not** pause. From the cut on it
  goes on at `swap_speed` (10 %) on the filament still in the buffer; the P3 drives the rest out by itself, the
  new filament loads by itself 2 s after it is inserted (`[p3_job] swap_auto`), the P3 splices it on and the
  speed goes back. Only if the buffer gets down to `swap_reserve` (15 mm usable) first, the pause above follows.
  `swap_mode: pause` always pauses.
  `swap_match: 1` (off by default): when an input runs out while printing, the link looks in the print file's
  slots (`filament_colour` and `filament_type`; PrusaSlicer writes all of them, used or not) for another input with
  the same colour and material that has filament at its switch, and goes on with it at once ("use another input":
  it takes all remaining pieces of the empty one, no user needed). The slicer's slots have to match the spools on
  the P3 (the P3 cannot see colours). No such input: the usual exchange. At the print start the printer (dialog)
  and the P3 screen show which inputs stand in for which (inputs of the same filament without filament at their
  switch are listed, not used): **Acknowledge** loads them to their park positions while the P3 prepares,
  **Abort** cancels the print (`SPLICER_SWAP ACTION=match_ok|match_abort`).
  **Another filament instead:** while the exchange waits (eject / load), press *another* input's number on the P3
  screen (or *Use input N* in the dialog, `SPLICER_SWAP INPUT=N ACTION=use`): that input takes every piece of the
  exchanged one from now on (also in plan parts sent later). After a cut its filament is homed and spliced on;
  otherwise nothing moves (its next splice homes it). Choosing the input that feeds merges those pieces into it
  (their joints go). The rest of the old filament stays in its input.
  **Runout at a splice switch-over:** the presence switches of the inputs the plan still needs are watched through
  a splice too. An input that ran out right at the switch-over (its park pulls the rest back over the switch) is
  remembered and exchanged right after the splice, not only when it is needed again.
  **Runout during the preparation** (before the print starts): detected too. The printer already waits in
  `SPLICER_PRINT_START`, so only the dialog appears (no pause, no standby); the P3 exchanges the spool, then the
  preparation and the loading go on. A free tip near the extruder is pulled back first so the splice cannot push
  it past the gears; once the printer is taking the tip in, the exchange waits until the extruder holds it.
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

Updates with Moonraker (the component needs a Moonraker restart, the macros a Klipper restart):

```ini
[update_manager klipper_p3_link]
type: git_repo
path: ~/klipper_p3_link
origin: https://github.com/XylenC4/klipper_p3_link.git
primary_branch: main
managed_services: moonraker klipper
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
#splice_offset: 0       # mm: joint later (+) / earlier (-) than the tool change (default: the P3 screen, Menu >
                        # Splice offset, overrides it from the next print on; the running print keeps its plan)
#end_margin: 50         # mm the tail is still in the extruder gears when the print ends
#hot_margin: 5          # C: extruder moves wait until the nozzle is this close to its target
#swap_standby_temp: 150 # C: nozzle while the P3 exchanges filament (the part fan at swap_fan_speed until it is there)
#swap_fan_speed: 1.0
```

printer.cfg: `[include p3_host.cfg]`. Slicer: `SPLICER_PRINT_START` anywhere in the start G-code (before any
extrusion; if the nozzle is not hot when the P3 is ready to load, the printer and the P3 screen ask to heat it),
followed by the first tool, `T{initial_tool}` in PrusaSlicer / OrcaSlicer, `SPLICER_PRINT_END` in the end G-code
before the heaters go off; keep the tool changes `T<n>`. The slicer writes its own first `T<n>` only after the start
G-code: without `T{initial_tool}` a purge line in the start G-code counts as filament 1 (T0), and a print that starts
on another filament gets a first piece of a few mm on input 1 (refused: *the first colour change comes too early*).

```
M190 S{first_layer_bed_temperature[0]}
M109 S{first_layer_temperature[0]}
G28
SPLICER_PRINT_START
T{initial_tool}
G92 E0
G1 X20 Y5 Z0.4 F4000
G1 X100 Y5 E20 F500     ; purge line: already the first filament
G92 E0
```

Nozzle temperature: every extruder move of the link waits until the nozzle is within `hot_margin` of its
target, and nothing is extruded with a target below the printer's `min_extrude_temp` (`SPLICER_PRINT_START`
refuses then: heat in the start G-code before it; a load waits; the wizard shows why).
**Loading is always automatic** (a print needs both calibrations, so the lengths are known): the P3 stops the tip
10 mm before the extruder gears (`load_before_gears`); once the nozzle is hot the extruder turns and the P3 pushes,
both at 2 mm/s (`grab_speed`); the extruder goes on for 10 mm (`grab_check`) after the P3's push and the P3 encoder
has to show at least half of it. If not, twice more, then Mainsail and the P3 screen ask: *Try again*
(`SPLICER_LOAD_RETRY`) or cancel. Then the printer pulls the filament to the nozzle and the print starts.
First start: `SPLICER_CALIBRATE A=1 B=2` (see 7; with a cold nozzle Mainsail asks for a temperature (PLA /
PETG / ABS, `variable_temps`) or give `TEMP=210`: it heats while the P3 prepares; room for 300–900 mm of purged filament). The
calibration (offsets, scale) is kept in Moonraker's database (namespace `p3_link`).

### Purge tower: constant speed and own temperature (optional)

`tools/install.sh` also links the Klipper module `p3_tower`. Switch it on in `printer.cfg`, then restart Klipper:

```ini
[p3_tower]
#enabled: True
speed: 140              # mm/s of every extruding tower move (0: the slicer's speeds)
temperature: 220        # C while a colour change purges (0: the print temperature)
#first_layer_speed: 0   # mm/s on the first layer (0: the slicer's speeds, it has to stick)
#heat_lead: 17          # s before the purge the heating starts
#cool_lead: 10          # s before the end of the purge it goes back to the print temperature
```

- At `SPLICER_PRINT_START` the link reads the tower's places from the print file (`;TYPE:Wipe tower`) and sends them
  to Klipper as byte ranges of the file; the file itself is not changed. The console shows the speed, the flow it
  means, and the number of hotter colour changes.
- Amounts and path stay the slicer's, so the splice plan does not change. Travels and the part keep their speeds.
- `M220` still scales the tower, so the link can slow it down while the P3 splices.
- Heating and cooling run while printing, without a wait: the last lines before the purge are a little hotter. The
  nozzle goes back to the temperature the file or the user has set.

## Simulation and tests

```bash
python3 tests/test_planner.py
python3 tests/test_core.py
python3 tests/test_tower.py
python3 tests/test_component.py                      # needs tornado
python3 -P sim/sim_e2e.py
python3 -P sim/sim_file.py print.gcode --splice-offset 30
```

Run from the repository's top folder. The simulation uses the P3 modules (`klippy/extras`) of a
[klipper_p3_CM3](https://github.com/XylenC4/klipper_p3_CM3) checkout next to this one (`../klipper_p3_CM3`) or in
the home folder; `P3_EXTRAS=<dir>` points it at another copy.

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
