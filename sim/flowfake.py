# Motion-queue model for the offline tests of the P3 Klipper modules: manual_stepper.trapq_append
# segments run in simulated print time. The clock (= reactor monotonic = MCU print time) only advances
# in reactor.pause() and toolhead.wait_moves(); while it advances, the queued segments move the
# simulated filament in small time steps, so a condition seen during a move comes with the realistic
# overshoot of what was already queued.
class Clock:
    STEP = 0.01
    def __init__(self):
        self.t = 0.
        self.segs = []          # [stepper, t0, at, ct, dt, v0, vc, a, sign, applied]
        self.hook = None        # hook({stepper: delta}) applies one time step to the world
    def monotonic(self):
        return self.t
    def estimated_print_time(self, t):
        return t
    def append(self, st, t0, at, ct, dt, sign, v0, vc, a):
        self.segs.append([st, t0, at, ct, dt, v0, vc, a, sign, 0.])
    @staticmethod
    def dist(seg, t):
        st, t0, at, ct, dt, v0, vc, a, sign, applied = seg
        x = min(max(0., t - t0), at + ct + dt)
        if x <= at:
            d = v0 * x + .5 * a * x * x
        elif x <= at + ct:
            d = (v0 + vc) * .5 * at + vc * (x - at)
        else:
            y = x - at - ct
            d = (v0 + vc) * .5 * at + vc * ct + vc * y - .5 * a * y * y
        return sign * d
    def end(self):
        return max([s[1] + s[2] + s[3] + s[4] for s in self.segs] + [self.t])
    def advance(self, t):
        while self.t < t - 1e-9:
            nt = min(t, self.t + self.STEP)
            deltas = {}
            for s in self.segs:
                d = self.dist(s, nt) - s[9]
                if abs(d) > 1e-12:
                    deltas[s[0]] = deltas.get(s[0], 0.) + d
                    s[9] += d
            self.t = nt
            if deltas:
                if self.hook:
                    self.hook(deltas)
                else:
                    for st, d in deltas.items():
                        st.apply(d)
            self.segs = [s for s in self.segs if s[1] + s[2] + s[3] + s[4] > self.t]
        self.t = max(self.t, t)
    def wait_moves(self):
        self.advance(self.end())

class QueueMixin:
    # mix into a fake manual_stepper: provides trapq, trapq_append, next_cmd_time, motion_queuing;
    # the fake must define apply(d) (world effect of d mm without touching commanded_pos)
    trapq = None
    next_cmd_time = 0.
    def bind_clock(self, clock):
        self.clock = clock
        self.motion_queuing = type('MQ', (), {'note_mcu_movequeue_activity': lambda s, t: None})()
        return self
    def sync_print_time(self):
        self.next_cmd_time = max(self.next_cmd_time, self.clock.t + 0.1)
    def trapq_append(self, tq, t0, at, ct, dt, x, y, z, rx, ry, rz, v0, vc, a):
        self.clock.append(self, t0, at, ct, dt, rx, v0, vc, a)
