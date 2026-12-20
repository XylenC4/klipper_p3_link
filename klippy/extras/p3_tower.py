# Purge tower of a P3 print: constant speed and own nozzle temperature, for the slicer's wipe tower only.
#
#   [p3_tower]                  (printer.cfg)
#   #enabled: True
#   speed: 140                  # mm/s of every extruding tower move (0: the slicer's speeds)
#   temperature: 220            # C while a colour change purges (0: the print temperature)
#   #first_layer_speed: 0       # mm/s on the first layer (0: the slicer's speeds, it has to stick)
#   #heat_lead: 17              # s before the purge the heating starts (a nozzle takes about that for 10 C)
#   #cool_lead: 10              # s before the end of the purge it goes back to the print temperature
#
# The P3 link reads the tower's places from the print file at SPLICER_PRINT_START and sends them as byte ranges of
# the file (_SPLICER_TOWER_PLAN); here each move coming from the file is compared with them. The print file is not
# changed, M220 (and the link's slowing down while the P3 splices) still scales the tower speed.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import bisect, logging

class P3Tower:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.enabled = config.getboolean('enabled', True)
        self.speed = config.getfloat('speed', 0., minval=0.)
        self.temperature = config.getfloat('temperature', 0., minval=0.)
        self.first_layer_speed = config.getfloat('first_layer_speed', 0., minval=0.)
        config.getfloat('heat_lead', 17., minval=0.)        # used by the link (it reads the settings)
        config.getfloat('cool_lead', 10., minval=0.)
        self.next_transform = None
        self.gcode_move = self.sdcard = self.heater = None
        self.last = [0., 0., 0., 0.]
        self._clear()
        gcode = self.printer.lookup_object('gcode')
        gcode.register_command('_SPLICER_TOWER_PLAN', self.cmd_TOWER_PLAN, desc=self.cmd_TOWER_PLAN_help)
        self.printer.register_event_handler('klippy:ready', self._ready)
        self.printer.register_event_handler('virtual_sdcard:reset_file', self._clear)
    def _ready(self):
        self.sdcard = self.printer.lookup_object('virtual_sdcard', None)
        if not self.enabled or self.sdcard is None:
            return
        extruder = self.printer.lookup_object('extruder', None)
        self.heater = extruder.get_heater() if extruder is not None else None
        # outermost: the speed is set before bed mesh / skew split and turn the move
        self.gcode_move = self.printer.lookup_object('gcode_move')
        self.next_transform = self.gcode_move.set_move_transform(self, force=True)
        self.last = list(self.next_transform.get_position())
    def _clear(self):
        self.size = 0               # of the print file the plan belongs to
        self.ranges = {'TOWER': [], 'FIRST': [], 'HEAT': []}    # sorted [(first byte, byte behind the last)]
        self.base = None            # print temperature to go back to (None: not heated up by us)
    cmd_TOWER_PLAN_help = "Purge tower (internal, from the P3 link): byte ranges of the print file"
    def cmd_TOWER_PLAN(self, gcmd):
        if gcmd.get_int('CLEAR', 0):
            self._clear()
            self.size = gcmd.get_int('SIZE', 0)
        for key, known in self.ranges.items():
            text = gcmd.get(key, '')
            if text:
                try:
                    new = [tuple(int(x) for x in r.split(':')) for r in text.split(',')]
                    if any(len(r) != 2 or r[0] >= r[1] for r in new):
                        raise ValueError()
                except ValueError:
                    raise gcmd.error("_SPLICER_TOWER_PLAN: bad %s" % (key,))
                known.extend(new)
                known.sort()
    def _in(self, key, pos):
        ranges = self.ranges[key]
        k = bisect.bisect_right(ranges, (pos, float('inf'))) - 1
        return k >= 0 and pos < ranges[k][1]
    def _heat(self, pos):
        target = self.heater.target_temp
        if self._in('HEAT', pos):
            # also after a M104 of the file inside the tower: its value is the print temperature then. 0 (heater
            # switched off) and print temperatures above ours are left alone
            if target and target < self.temperature:
                self.base = target
                self.heater.set_temp(self.temperature)
        elif self.base is not None:
            if target == self.temperature:
                self.heater.set_temp(self.base)
            self.base = None
    # ---- G-code move transform
    def get_position(self):
        self.last = list(self.next_transform.get_position())
        return list(self.last)
    def move(self, newpos, speed):
        last, self.last = self.last, list(newpos)
        sd = self.sdcard
        if self.size and sd.cmd_from_sd and sd.file_size == self.size:
            pos = sd.file_position
            if self.temperature and self.heater is not None:
                self._heat(pos)
            if newpos[3] > last[3] and (newpos[0] != last[0] or newpos[1] != last[1]):
                v = 0.
                if self._in('TOWER', pos):
                    v = self.speed
                elif self._in('FIRST', pos):
                    v = self.first_layer_speed
                if v:
                    speed = v * self.gcode_move.get_status()['speed_factor']
        self.next_transform.move(newpos, speed)
    def get_status(self, eventtime):
        return {'enabled': self.enabled, 'speed': self.speed, 'temperature': self.temperature,
                'purges': len(self.ranges['HEAT']), 'heating': self.base is not None}

def load_config(config):
    return P3Tower(config)
