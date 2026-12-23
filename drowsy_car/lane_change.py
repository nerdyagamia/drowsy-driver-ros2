"""Emergency pull-over state machine (pure Python, shared by ROS node and standalone sim).

States
  IDLE        car waiting for 'start'
  CRUISE      driving straight at cruise speed
  SIGNAL      driver is drowsy: blinker on toward the free side, keep checking that
              the target lane stays free for `signal_time` seconds
  WAIT_GAP    neither side is free: hazards on, slow down, keep looking for a gap
  LANE_CHANGE open-loop S-curve (two opposite constant-curvature arcs) that moves the
              car sideways by exactly `lane_width` (on hardware: calibrate speeds!)
  STOPPING    decelerate to standstill, hazards on
  STOPPED     standing still with hazards until the driver resets
  ESTOP       manual emergency stop

The alarm follows the CURRENT drowsy input (it stops as soon as the driver is
awake again), but a pull-over that has started always continues to STOPPED.

The sonar readings are distances in metres along the two REAR-corner beams
(angled 45 deg backward-outward, like side mirrors); a lane is considered free when its reading is > `free_threshold` (or no
echo at all) and the reading is fresh.
"""
import math
from dataclasses import dataclass


@dataclass
class LaneChangeParams:
    cruise_speed: float = 0.25        # m/s
    lane_width: float = 0.50          # m (lateral displacement of the manoeuvre)
    turn_rate: float = 0.6            # rad/s used for the S-curve
    straighten_gain: float = 1.0      # length of the 2nd (straightening) arc relative to the 1st;
                                      # >1 if the real car stays crooked after the turn
    free_threshold: float = 0.90      # m along the 45-deg rear beam (~0.64 m sideways) above this => lane free
    signal_time: float = 2.0          # s blinker before moving over
    gap_timeout: float = 12.0         # s waiting for a gap before stopping in lane
    wait_speed_factor: float = 0.4    # slow down while waiting for a gap (let traffic pass)
    blind_spot_hold: float = 4.0      # s a side stays BLOCKED after its last echo: a car that
                                      # overtakes leaves the rear beam while still alongside
    decel: float = 0.08               # m/s^2 comfortable deceleration
    prefer: str = 'right'             # side preferred when both are free
    sensor_timeout: float = 0.6       # s, older readings count as "blocked"
    max_range: float = 4.0


class LaneChangeLogic:
    def __init__(self, params=None):
        self.p = params or LaneChangeParams()
        self.reset(start=False)

    # ----------------------------------------------------------------- commands
    def reset(self, start=False):
        self.state = 'CRUISE' if start else 'IDLE'
        self.t_state = 0.0
        self.target = None
        self.v = self.p.cruise_speed if start else 0.0
        self.w = 0.0
        self.blinker = 'off'
        self.alarm = False
        self.drowsy = False
        self.info = ''
        self._clock = 0.0
        self._blocked_at = {'left': -math.inf, 'right': -math.inf}

    def start(self):
        if self.state in ('IDLE', 'STOPPED', 'ESTOP'):
            self.reset(start=True)

    def estop(self):
        self.state, self.t_state = 'ESTOP', 0.0
        self.v = self.w = 0.0
        self.blinker = 'hazard'

    # ----------------------------------------------------------------- helpers
    def side_free(self, dist, age):
        if age is None or age > self.p.sensor_timeout:
            return False                       # no fresh data => assume unsafe
        if dist is None or math.isinf(dist) or dist <= 0.0 or dist >= self.p.max_range:
            return True                        # no echo => nothing there
        return dist > self.p.free_threshold

    def _free_with_hold(self, side, reading):
        """Rear 'mirror' sensors: once a car was seen, keep the side blocked for
        blind_spot_hold seconds after it leaves the beam (it may be right beside us)."""
        if not self.side_free(*reading):
            self._blocked_at[side] = self._clock
            return False
        return self._clock - self._blocked_at[side] >= self.p.blind_spot_hold

    def choose_side(self, left_free, right_free):
        if left_free and right_free:
            return self.p.prefer
        if right_free:
            return 'right'
        if left_free:
            return 'left'
        return None

    def _go(self, state):
        self.state, self.t_state = state, 0.0

    def manoeuvre(self):
        """Arc angle/time of each half of the S-curve for the current speed."""
        v, W, d = max(self.v, 0.05), self.p.turn_rate, self.p.lane_width
        r = v / W
        c = 1.0 - d / (2.0 * r)
        if c < -1.0:                           # not reachable with this turn rate -> 90 deg arcs
            c = -1.0
        phi = math.acos(max(-1.0, min(1.0, c)))
        return phi / W                         # time per arc

    # ----------------------------------------------------------------- main
    def update(self, dt, drowsy, left, right):
        """left/right: (distance_m or None, age_s or None). Returns (v, w)."""
        p = self.p
        self.t_state += dt
        self._clock += dt
        lf = self._free_with_hold('left', left)
        rf = self._free_with_hold('right', right)

        self.alarm = bool(drowsy)              # sound only while the driver is drowsy
        if drowsy and not self.drowsy and self.state == 'CRUISE':
            self.drowsy = True                 # latched: manoeuvre is never cancelled
            side = self.choose_side(lf, rf)
            if side:
                self.target = side
                self.blinker = side
                self._go('SIGNAL')
            else:
                self.blinker = 'hazard'
                self._go('WAIT_GAP')

        st = self.state
        if st == 'IDLE':
            self.v = self.w = 0.0
        elif st == 'CRUISE':
            self.v, self.w = p.cruise_speed, 0.0
        elif st == 'SIGNAL':
            self.w = 0.0                       # keep current speed (slow after WAIT_GAP)
            still_free = lf if self.target == 'left' else rf
            if not still_free:                 # target lane got occupied -> look again
                side = self.choose_side(lf, rf)
                if side:
                    self.target, self.blinker = side, side
                    self.t_state = 0.0
                else:
                    self.blinker = 'hazard'
                    self._go('WAIT_GAP')
            elif self.t_state >= p.signal_time:
                self._t_arc = self.manoeuvre()
                self._go('LANE_CHANGE')
        elif st == 'WAIT_GAP':
            self.v = max(self.v - p.decel * dt, p.cruise_speed * p.wait_speed_factor)
            self.w = 0.0
            side = self.choose_side(lf, rf)
            if side:
                self.target, self.blinker = side, side
                self._go('SIGNAL')
            elif self.t_state >= p.gap_timeout:
                self.blinker = 'hazard'
                self._go('STOPPING')
        elif st == 'LANE_CHANGE':
            sgn = 1.0 if self.target == 'left' else -1.0
            t = self.t_state
            if t < self._t_arc:
                self.w = sgn * p.turn_rate
            elif t < (1.0 + max(p.straighten_gain, 0.0)) * self._t_arc:
                self.w = -sgn * p.turn_rate
            else:
                self.w = 0.0
                self.blinker = 'hazard'
                self._go('STOPPING')
        elif st == 'STOPPING':
            self.w = 0.0
            self.v = max(self.v - p.decel * dt, 0.0)
            if self.v <= 1e-3:
                self.v = 0.0
                self._go('STOPPED')
        elif st in ('STOPPED', 'ESTOP'):
            self.v = self.w = 0.0

        self.info = f'{self.state}' + (f' -> {self.target}' if self.target else '') + \
            f'  L={"free" if lf else "BLOCKED"} R={"free" if rf else "BLOCKED"}'
        return self.v, self.w
