"""DDBoat navigation logic -- pure python, no hardware access (so it can be tested offline).

No compass is used:
  * short-term heading  = integration of the gyro (IMU z axis, z points DOWN, so a
                          positive rate is a turn to the RIGHT = heading increasing)
  * absolute heading    = GPS course over ground (COG), used to correct the gyro
                          while the boat is moving fast enough
  * position            = GPS (local east/north frame in meters)

Modes:
  IDLE    motors stopped
  MANUAL  motors follow the last "M left right" command
  GO      drive straight, holding the heading (gyro) it had when the command was given
  TURN    rotate in place by a relative angle (>0 = right), then stop
  HOME    drive back to the home point (position at start, or set with set_home_here)
  SPINTEST  self-measurement: spin on the spot with growing power, learn spin_min / spin_max
  SHAPE   draw a square / triangle / circle on the water, starting where the boat is and
          going first in the direction its bow points (turning right). Wind / current drift is
          corrected: the boat follows the LINES between the corners (cross-track correction),
          not just the corners.
  GOTO    drive to a GPS point given as latitude / longitude (e.g. copied from Google Maps),
          then (by default) come back home. Same steering logic as HOME.

Positions: GPS latitude / longitude are turned into a flat local frame in meters (x = east,
y = north) around the first GPS fix m, with the formulas from the course:
    x = rho0 * cos(ly) * sin(lx - lx_m)        (lx = longitude, ly = latitude, rho0 = Earth radius)
    y = rho0 * sin(ly - ly_m)
"""
from __future__ import print_function
import math

EARTH_R = 6371000.0
KNOT = 0.514444                 # m/s per knot
GYRO_DPS_PER_LSB = 0.070        # LSM6DS33 gyro, full scale 2000 dps (see imu9_driver_v2)

MODES = ("IDLE", "MANUAL", "GO", "TURN", "HOME", "SPINTEST", "SHAPE", "GOTO")
SHAPES = ("square", "triangle", "circle")


def shape_points(kind, size):
    """Corners of a shape in the boat frame: (forward, right) in meters.

    Starts and ends at (0, 0), first side straight ahead, the boat always turns right.
    square / triangle: size = side length. circle: size = diameter (drawn as a polygon of short sides).
    """
    a = float(size)
    if kind == "square":
        return [(0.0, 0.0), (a, 0.0), (a, a), (0.0, a), (0.0, 0.0)]
    if kind == "triangle":
        return [(0.0, 0.0), (a, 0.0), (a / 2.0, a * math.sqrt(3.0) / 2.0), (0.0, 0.0)]
    if kind == "circle":
        r = a / 2.0
        n = int(clamp(round(2.0 * math.pi * r / 3.0), 12, 36))   # sides of ~3 m
        pts = []
        for i in range(n + 1):
            phi = 2.0 * math.pi * i / n
            pts.append((r * math.sin(phi), r - r * math.cos(phi)))  # centre is r meters to the right
        pts[-1] = (0.0, 0.0)
        return pts
    raise ValueError("unknown shape: %s" % kind)


def shape_to_world(pts, origin, heading_deg):
    """(forward, right) points -> (east, north), first side along heading_deg."""
    h = math.radians(heading_deg)
    sh, ch = math.sin(h), math.cos(h)
    return [(origin[0] + f * sh + r * ch, origin[1] + f * ch - r * sh) for f, r in pts]


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def nmea_to_deg(value, hemi):
    """NMEA ddmm.mmmm (or dddmm.mmmm) + hemisphere -> signed decimal degrees."""
    deg = int(value / 100)
    d = deg + (value - deg * 100) / 60.0
    return -d if hemi in ("S", "W") else d


def parse_latlon(text):
    """Coordinates as Google Maps gives them -> (lat, lon) in decimal degrees.

    Accepts "48.19912, -3.01478" (right click on the map), "48.19912 -3.01478" and
    48°11'56.8"N 3°00'53.2"W (shown on a place card). Raises ValueError otherwise.
    """
    import re
    t = text.strip().replace("\u2032", "'").replace("\u2033", '"').replace("''", '"')
    dms = re.findall(r"(\d+(?:\.\d+)?)\s*°\s*(?:(\d+(?:\.\d+)?)\s*'\s*)?(?:(\d+(?:\.\d+)?)\s*\"\s*)?([NSEWnsew])", t)
    if len(dms) == 2:
        out = []
        for d, m, sec, hemi in dms:
            v = float(d) + float(m or 0) / 60.0 + float(sec or 0) / 3600.0
            out.append(-v if hemi.upper() in "SW" else v)
        lat, lon = out if dms[0][3].upper() in "NS" else out[::-1]
    else:
        nums = re.findall(r"[-+]?\d+(?:\.\d+)?", t)
        if len(nums) != 2:
            raise ValueError("cannot read coordinates %r (use e.g. 48.19912, -3.01478)" % text)
        lat, lon = float(nums[0]), float(nums[1])
    if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
        raise ValueError("coordinates out of range: %r" % text)
    return lat, lon


class LocalFrame(object):
    """Flat local frame around m = (lat0, lon0): x = east, y = north, in meters.

    Formulas from the course (angles in radians, rho0 = Earth radius):
        x = rho0 * cos(ly) * sin(lx - lx_m)
        y = rho0 * sin(ly - ly_m)
    and their exact inverse.
    """

    def __init__(self, lat0, lon0):
        self.lat0 = lat0
        self.lon0 = lon0

    def to_xy(self, lat, lon):
        ly, lx = math.radians(lat), math.radians(lon)
        return (EARTH_R * math.cos(ly) * math.sin(lx - math.radians(self.lon0)),
                EARTH_R * math.sin(ly - math.radians(self.lat0)))

    def to_latlon(self, e, n):
        ly = math.radians(self.lat0) + math.asin(clamp(n / EARTH_R, -1.0, 1.0))
        lx = math.radians(self.lon0) + math.asin(clamp(e / (EARTH_R * math.cos(ly)), -1.0, 1.0))
        return math.degrees(ly), math.degrees(lx)


class NavConfig(object):
    """Tunable parameters. Defaults are a first guess: tune them on the water."""

    def __init__(self, **kw):
        self.auto_max = 120          # max |command| of one propeller in GO/TURN/HOME
        self.cruise = 80             # forward command for GO and HOME
        self.kp_heading = 1.2        # steering command per degree of heading error
        self.max_steer = 60          # max steering part of the command
        self.spin_min = 45           # command needed to rotate the boat in place
        self.spin_max = 80
        self.kp_spin = 1.0
        self.turn_tol = 6.0          # deg
        self.turn_hold = 0.6         # s inside tolerance (and not rotating) = done
        self.turn_timeout = 25.0     # s
        self.go_max_time = 300.0     # s, GO stops by itself after this
        self.arrive_radius = 4.0     # m, HOME / GOTO is done inside this distance
        self.home_timeout = 900.0    # s, also the limit for each leg of GOTO
        self.gps_timeout = 5.0       # s without GPS fix -> HOME stops
        self.acquire_time = 25.0     # s allowed to find a GPS course before HOME starts
        self.min_cog_speed = 0.5     # m/s, below this GPS course is ignored
        self.cog_gain = 0.3          # how fast gyro heading is pulled to the GPS course
        self.shape_size = 20.0       # m, side of square / triangle, diameter of circle (keys 1 2 3)
        self.shape_lookahead = 6.0   # m, how far ahead on the line the boat aims: smaller = tighter but more wobbly
        self.shape_ki = 0.4          # deg per (m*s): slowly cancels a steady side drift (wind). 0 = off
        self.shape_switch = 1.0      # m before a corner where the next side starts
        self.shape_timeout = 600.0   # s, SHAPE stops by itself after this
        for k, v in kw.items():
            if not hasattr(self, k):
                raise AttributeError("unknown NavConfig parameter: %s" % k)
            setattr(self, k, v)


class HeadingEstimator(object):
    """Gyro integration (relative yaw) + GPS course (absolute offset)."""

    def __init__(self, min_cog_speed=0.5, cog_gain=0.3):
        self.min_cog_speed = min_cog_speed
        self.cog_gain = cog_gain
        self.bias = 0.0              # gyro bias, deg/s
        self.scale = 1.0             # gyro scale factor (can be negative), set by the 360 deg hand calibration
        self.yaw_raw = 0.0           # unscaled integral, used by that calibration
        self.calibrated = False
        self.yaw = 0.0               # integrated yaw, deg, clockwise positive, unbounded
        self.rate = 0.0              # bias-corrected yaw rate, deg/s
        self.offset = None           # absolute heading = yaw + offset (None = unknown)

    def set_bias(self, bias_dps):
        self.bias = bias_dps
        self.calibrated = True

    def update_gyro(self, gz_dps, dt):
        r = gz_dps - self.bias
        self.yaw_raw += r * dt
        self.rate = r * self.scale
        self.yaw += self.rate * dt

    def update_cog(self, cog_deg, speed_mps):
        if cog_deg is None or speed_mps < self.min_cog_speed or abs(self.rate) > 12.0:
            return
        meas = (cog_deg - self.yaw) % 360.0
        if self.offset is None:
            self.offset = meas
        else:
            self.offset = (self.offset + self.cog_gain * wrap180(meas - self.offset)) % 360.0

    def heading(self):
        if self.offset is None:
            return None
        return (self.yaw + self.offset) % 360.0


class Navigator(object):
    def __init__(self, cfg=None, has_gyro=True, has_gps=True):
        self.cfg = cfg or NavConfig()
        self.has_gyro = has_gyro
        self.has_gps = has_gps
        self.est = HeadingEstimator(self.cfg.min_cog_speed, self.cfg.cog_gain)
        self.frame = None
        self.pos = None              # (east, north) m
        self.pos_time = None
        self._recent = []            # last 3 fixes, to smooth the arrival check
        self.sog = 0.0
        self.home = None
        self.home_auto = True        # home follows the average resting position until the boat moves
        self._home_n = 0
        self.mode = "IDLE"
        self.manual = (0, 0)
        self.events = []             # human readable messages for the operator
        self._t_start = 0.0
        self._t_ok = None
        self._t_acq = None
        self._target_yaw = 0.0
        self._go_thr = 0
        self.calib_changed = False   # set when gyro_scale / spin_min / spin_max changed (server saves them)
        self._scale_start = None
        self._spin_steps = []
        self._spin_i = 0
        self._spin_t0 = 0.0
        self._spin_rates = []
        self._spin_table = []
        self.shape = None            # (kind, size) of the shape being drawn
        self.path = None             # its corners in (east, north), None until the heading is known
        self.leg = 0                 # current side: from path[leg] to path[leg + 1]
        self.xte = 0.0               # cross-track error, m (> 0 = boat is right of the line)
        self._shape_origin = None
        self._xte_int = 0.0
        self._t_prev = None
        self._leg_fix = None
        self.goal = None             # GOTO target in (east, north) m
        self.goal_ll = None          # ... and as (lat, lon)
        self._goto_back = True

    # ------------------------------------------------------------ sensors in
    def on_gyro(self, gz_dps, dt):
        if dt <= 0 or dt > 0.5:
            return
        self.est.update_gyro(gz_dps, dt)
        # slow gyro bias tracking, only while the boat sits still
        if self.mode == "IDLE" and self.est.calibrated and abs(self.est.rate) < 1.5 and self.sog < 0.3:
            self.est.bias += 0.005 * (gz_dps - self.est.bias)

    def on_gps(self, lat, lon, sog_mps, cog_deg, now):
        if self.frame is None:
            self.frame = LocalFrame(lat, lon)
        self.pos = self.frame.to_xy(lat, lon)
        self.pos_time = now
        self._recent = (self._recent + [self.pos])[-3:]
        self.sog = sog_mps
        if self.home is None:
            self.home = self.pos
            self._home_n = 1
        elif self.home_auto and self.mode == "IDLE" and sog_mps < 0.3 and self._home_n < 20:
            self._home_n += 1
            k = 1.0 / self._home_n
            self.home = (self.home[0] + k * (self.pos[0] - self.home[0]),
                         self.home[1] + k * (self.pos[1] - self.home[1]))
        self.est.update_cog(cog_deg, sog_mps)

    # ------------------------------------------------------------- commands
    def _fresh_pos(self, now):
        return self.pos is not None and (now - self.pos_time) <= self.cfg.gps_timeout

    def _need_gyro(self):
        if not self.has_gyro:
            return "no gyro (IMU not available)"
        if not self.est.calibrated:
            return "gyro not calibrated: keep the boat still and press Z"
        return None

    def _begin(self, mode, now):
        self.mode = mode
        self._t_start = now
        self._t_ok = None
        self._t_acq = None
        self.home_auto = False

    def _finish(self, msg):
        self.mode = "IDLE"
        self.manual = (0, 0)
        self.events.append(msg)

    def command_manual(self, left, right):
        self.mode = "MANUAL"
        self.manual = (int(left), int(right))
        if self.manual != (0, 0):
            self.home_auto = False

    def command_stop(self, msg=None):
        was = self.mode
        self.mode = "IDLE"
        self.manual = (0, 0)
        if msg and was != "IDLE":
            self.events.append(msg)

    def command_go(self, throttle, now):
        err = self._need_gyro()
        if err:
            return False, err
        self._begin("GO", now)
        self._go_thr = clamp(int(throttle), -self.cfg.auto_max, self.cfg.auto_max)
        self._target_yaw = self.est.yaw
        return True, "go straight, throttle %d" % self._go_thr

    def command_turn(self, delta_deg, now):
        err = self._need_gyro()
        if err:
            return False, err
        self._begin("TURN", now)
        self._target_yaw = self.est.yaw + delta_deg
        return True, "turn %+d deg" % delta_deg

    def command_home(self, now):
        err = self._need_gyro()
        if err:
            return False, err
        if not self.has_gps:
            return False, "no GPS"
        if self.home is None or not self._fresh_pos(now):
            return False, "no GPS fix yet"
        d = self._dist_bearing()[0]
        if d <= self.cfg.arrive_radius:
            return False, "already at home (%.1f m)" % d
        self._begin("HOME", now)
        return True, "going home, %.0f m" % d

    def command_goto(self, lat, lon, now, back=True):
        """Drive to a GPS point (lat, lon in decimal degrees), then come back home if back=True."""
        err = self._need_gyro()
        if err:
            return False, err
        if not self.has_gps:
            return False, "no GPS"
        if self.frame is None or not self._fresh_pos(now):
            return False, "no GPS fix yet"
        goal = self.frame.to_xy(float(lat), float(lon))
        d = math.hypot(goal[0] - self.pos[0], goal[1] - self.pos[1])
        if d > 2000.0:
            return False, "target is %.0f m away: check the coordinates (lat, lon order?)" % d
        if d <= self.cfg.arrive_radius:
            return False, "already at the target (%.1f m)" % d
        if back and self.home is None:
            return False, "no home point yet"
        self._begin("GOTO", now)
        self.goal = goal
        self.goal_ll = (float(lat), float(lon))
        self._goto_back = back
        brg = math.degrees(math.atan2(goal[0] - self.pos[0], goal[1] - self.pos[1])) % 360.0
        self.events.append("target E%.1f N%.1f (%.6f %.6f)" % (goal[0], goal[1], float(lat), float(lon)))
        return True, "going to the target: %.0f m, bearing %.0f deg%s" % (d, brg, ", then back home" if back else "")

    def command_shape(self, kind, size, now):
        """Draw a shape starting HERE, first side in the direction the bow points, turning right."""
        kind = kind.lower()
        if kind not in SHAPES:
            return False, "unknown shape %s (use %s)" % (kind, " / ".join(SHAPES))
        size = float(size) if size is not None else self.cfg.shape_size
        if not 4.0 <= size <= 200.0:
            return False, "shape size must be 4..200 m"
        err = self._need_gyro()
        if err:
            return False, err
        if not self.has_gps:
            return False, "no GPS"
        if not self._fresh_pos(now):
            return False, "no GPS fix yet"
        self._begin("SHAPE", now)
        n = len(self._recent)
        self._shape_origin = (sum(p[0] for p in self._recent) / n, sum(p[1] for p in self._recent) / n)
        self.shape = (kind, size)
        self.path = None
        self.leg = 0
        self.xte = 0.0
        self._xte_int = 0.0
        self._t_prev = None
        self._leg_fix = None
        self._target_yaw = self.est.yaw          # the first side goes where the bow points now
        if self.est.offset is not None:
            self._build_path()
        return True, "drawing a %s of %.0f m from here (first side straight ahead, turning right)" % (kind, size)

    def _build_path(self):
        theta = (self._target_yaw + self.est.offset) % 360.0
        self.path = shape_to_world(shape_points(*self.shape), self._shape_origin, theta)
        self.events.append("%s %.1f m path ready: start E%.1f N%.1f first side heading %.0f, %d sides"
                           % (self.shape[0], self.shape[1], self._shape_origin[0], self._shape_origin[1], theta,
                              len(self.path) - 1))

    def toggle_scale_cal(self):
        """Gyro scale calibration: first call starts, second call finishes.
        In between the boat is turned BY HAND one full turn clockwise (bow goes to the right)."""
        if self.mode in ("GO", "TURN", "HOME", "SPINTEST", "SHAPE", "GOTO"):
            return False, "stop first (SPACE)"
        err = self._need_gyro()
        if err:
            return False, err
        if self._scale_start is None:
            self._scale_start = self.est.yaw_raw
            return True, ("scale calibration STARTED: now turn the boat BY HAND exactly one full turn "
                          "clockwise (bow to the right) back to where it began, then press K again")
        delta = self.est.yaw_raw - self._scale_start
        self._scale_start = None
        if abs(delta) < 200.0:
            return False, "only %.0f deg measured, a full 360 turn is needed. Press K to start again" % delta
        scale = 360.0 / delta
        if not 0.6 <= abs(scale) <= 1.6:
            return False, ("measured %.0f deg for a 360 deg turn (scale %.2f): that looks wrong, "
                           "press K and try again" % (delta, scale))
        self.est.scale = scale
        self.calib_changed = True
        extra = " (gyro sign was inverted, now corrected)" if scale < 0 else ""
        return True, "gyro scale = %.3f (gyro measured %.0f deg for the 360 turn)%s, saved" % (scale, delta, extra)

    def command_spintest(self, now):
        err = self._need_gyro()
        if err:
            return False, err
        self._begin("SPINTEST", now)
        top = min(self.cfg.auto_max, 120)
        self._spin_steps = list(range(30, top + 1, 5)) or [top]
        self._spin_i = 0
        self._spin_t0 = now
        self._spin_rates = []
        self._spin_table = []
        return True, "spin test: the boat turns on the spot (to the right) with growing power. Keep clear. SPACE stops"

    def _spin_finish(self):
        self.mode = "IDLE"
        self.manual = (0, 0)
        tab = self._spin_table
        self.events.append("spin test (power:deg/s) " + " ".join("%d:%.0f" % (c, r) for c, r in tab))
        moving = [(c, r) for c, r in tab if abs(r) >= 20.0]
        if not moving:
            self.events.append("the boat did not turn: check the propellers and free water. Nothing changed")
            return
        if sum(r for c, r in moving) < 0:
            self.events.append("WRONG DIRECTION: it turned LEFT when asked to turn RIGHT. Either the gyro sign "
                               "is inverted (do K, turning the boat clockwise by hand) or the left and right "
                               "propellers are swapped. Nothing changed")
            return
        c = self.cfg
        c.spin_min = int(min(moving[0][0] + 5, c.auto_max))
        reach = [cc for cc, r in tab if r >= 45.0]
        top = reach[0] if reach else tab[-1][0]
        c.spin_max = int(clamp(top, c.spin_min + 10, max(c.spin_min + 10, c.auto_max)))
        self.calib_changed = True
        self.events.append("spin_min=%d spin_max=%d (saved)" % (c.spin_min, c.spin_max))

    def set_param(self, key, value):
        """Change a NavConfig parameter (or gyro_scale) at run time. Returns (ok, message)."""
        if key == "gyro_scale":
            try:
                self.est.scale = float(value)
            except ValueError:
                return False, "bad value for gyro_scale"
            self.calib_changed = True
            return True, "gyro_scale=%.3f" % self.est.scale
        if key.startswith("_") or key not in vars(self.cfg):
            return False, "unknown parameter: %s" % key
        old = getattr(self.cfg, key)
        try:
            new = type(old)(value)
        except (TypeError, ValueError):
            return False, "bad value for %s: %s" % (key, value)
        setattr(self.cfg, key, new)
        self.est.min_cog_speed = self.cfg.min_cog_speed
        self.est.cog_gain = self.cfg.cog_gain
        if key in ("spin_min", "spin_max"):
            self.calib_changed = True
        return True, "%s=%s" % (key, new)

    def get_calib(self):
        return {"gyro_scale": self.est.scale, "spin_min": self.cfg.spin_min, "spin_max": self.cfg.spin_max}

    def apply_calib(self, d):
        for k in ("gyro_scale", "spin_min", "spin_max"):
            if k in d:
                self.set_param(k, d[k])
        self.calib_changed = False

    def set_home_here(self, now):
        if not self._fresh_pos(now):
            return False, "no GPS fix yet"
        self.home = self.pos
        self.home_auto = False
        return True, "home set here"

    # -------------------------------------------------------------- control
    def _dist_bearing(self):
        dE = self.home[0] - self.pos[0]
        dN = self.home[1] - self.pos[1]
        return math.hypot(dE, dN), math.degrees(math.atan2(dE, dN)) % 360.0

    def _drive(self, thr, err):
        c = self.cfg
        steer = clamp(c.kp_heading * err, -c.max_steer, c.max_steer)
        left = clamp(thr + steer, -c.auto_max, c.auto_max)
        right = clamp(thr - steer, -c.auto_max, c.auto_max)
        return int(left), int(right)

    def _spin(self, err):
        c = self.cfg
        top = min(c.spin_max, c.auto_max)
        s = clamp(c.kp_spin * err, -top, top)
        if abs(s) < c.spin_min:
            s = math.copysign(c.spin_min, err)
        return int(s), int(-s)

    def step(self, now):
        """Called ~10 Hz. Returns (left, right) motor commands."""
        c = self.cfg
        if self.mode == "IDLE":
            return 0, 0
        if self.mode == "MANUAL":
            return self.manual

        if self.mode == "GO":
            if now - self._t_start > c.go_max_time:
                self._finish("GO time limit reached, stopped")
                return 0, 0
            return self._drive(self._go_thr, wrap180(self._target_yaw - self.est.yaw))

        if self.mode == "TURN":
            err = wrap180(self._target_yaw - self.est.yaw)
            if abs(err) <= c.turn_tol:
                if abs(self.est.rate) < 10.0:
                    if self._t_ok is None:
                        self._t_ok = now
                    if now - self._t_ok >= c.turn_hold:
                        self._finish("turn done")
                else:
                    self._t_ok = None
                return 0, 0
            self._t_ok = None
            if now - self._t_start > c.turn_timeout:
                self._finish("turn timeout, stopped")
                return 0, 0
            return self._spin(err)

        if self.mode == "HOME":
            cmd, arrived = self._step_to_point(now, self.home, "home")
            if arrived is not None:
                self._finish("arrived home (%.1f m)" % arrived)
            return cmd

        if self.mode == "GOTO":
            cmd, arrived = self._step_to_point(now, self.goal, "target")
            if arrived is not None:
                if self._goto_back:
                    self.events.append("arrived at the target (%.1f m), going back home" % arrived)
                    self._begin("HOME", now)
                else:
                    self._finish("arrived at the target (%.1f m), stopped" % arrived)
            return cmd

        if self.mode == "SHAPE":
            return self._step_shape(now)

        if self.mode == "SPINTEST":
            cmd = self._spin_steps[self._spin_i]
            held = now - self._spin_t0
            if held >= 1.0:
                self._spin_rates.append(self.est.rate)
            if held >= 2.0:
                mean = sum(self._spin_rates) / max(1, len(self._spin_rates))
                self._spin_table.append((cmd, mean))
                self._spin_rates = []
                self._spin_i += 1
                self._spin_t0 = now
                if abs(mean) >= 45.0 or self._spin_i >= len(self._spin_steps):
                    self._spin_finish()
                    return 0, 0
                cmd = self._spin_steps[self._spin_i]
            return int(cmd), int(-cmd)

        return 0, 0

    def _step_to_point(self, now, target, name):
        """Steer to a point (east, north). Returns ((left, right), arrival distance or None).

        Logic: GPS position -> distance and bearing to the target -> heading error against the
        estimated heading -> spin on the spot if the error is large, else drive and steer.
        """
        c = self.cfg
        if not self._fresh_pos(now):
            self._finish("GPS lost, stopped")
            return (0, 0), None
        if now - self._t_start > c.home_timeout:
            self._finish("%s timeout, stopped" % name)
            return (0, 0), None
        dE, dN = target[0] - self.pos[0], target[1] - self.pos[1]
        dist, bearing = math.hypot(dE, dN), math.degrees(math.atan2(dE, dN)) % 360.0
        mx = sum(p[0] for p in self._recent) / len(self._recent)
        my = sum(p[1] for p in self._recent) / len(self._recent)
        if math.hypot(target[0] - mx, target[1] - my) <= c.arrive_radius:
            return (0, 0), dist
        h = self.est.heading()
        if h is None:
            # no absolute heading yet: go straight (gyro hold) until the GPS course gives one
            if self._t_acq is None:
                self._t_acq = now
                self._target_yaw = self.est.yaw
                self.events.append("finding GPS course, driving straight")
            if now - self._t_acq > c.acquire_time:
                self._finish("no GPS course (boat too slow?), stopped")
                return (0, 0), None
            return self._drive(min(c.cruise, c.auto_max), wrap180(self._target_yaw - self.est.yaw)), None
        err = wrap180(bearing - h)
        if abs(err) > 60.0:
            return self._spin(err), None
        thr = min(c.cruise, c.auto_max, 25.0 + 8.0 * dist) * max(0.3, math.cos(math.radians(err)))
        return self._drive(thr, err), None

    def _leg_geometry(self, p):
        a, b = self.path[self.leg], self.path[self.leg + 1]
        le, ln = b[0] - a[0], b[1] - a[1]
        length = math.hypot(le, ln)
        ue, un = le / length, ln / length
        along = (p[0] - a[0]) * ue + (p[1] - a[1]) * un
        return a, b, ue, un, along, length

    def _step_shape(self, now):
        c = self.cfg
        dt = 0.0 if self._t_prev is None else clamp(now - self._t_prev, 0.0, 0.5)
        self._t_prev = now
        if not self._fresh_pos(now):
            self._finish("GPS lost, shape stopped")
            return 0, 0
        if now - self._t_start > c.shape_timeout:
            self._finish("shape timeout, stopped")
            return 0, 0
        h = self.est.heading()
        if self.path is None:
            if h is None:
                # no absolute heading yet: drive straight ahead (that IS the first side) until the
                # GPS course tells where "ahead" is on the map
                if self._t_acq is None:
                    self._t_acq = now
                    self.events.append("finding GPS course, driving straight along the first side")
                if now - self._t_acq > c.acquire_time:
                    self._finish("no GPS course (boat too slow?), stopped")
                    return 0, 0
                return self._drive(min(c.cruise, c.auto_max), wrap180(self._target_yaw - self.est.yaw))
            self._build_path()

        # smoothed position (mean of the last 3 fixes): one noisy fix must not skip sides
        n = len(self._recent)
        pm = (sum(q[0] for q in self._recent) / n, sum(q[1] for q in self._recent) / n)
        a, b, ue, un, along, length = self._leg_geometry(pm)
        if along >= length - c.shape_switch and self.pos_time != self._leg_fix:
            self._leg_fix = self.pos_time                              # at most one side per GPS fix
            self.leg += 1
            self._xte_int = 0.0
            if self.leg >= len(self.path) - 1:
                self.xte = 0.0
                self._finish("%s done, back at the start" % self.shape[0])
                return 0, 0
            a, b, ue, un, along, length = self._leg_geometry(pm)
        # signed distance to the line, > 0 when the boat is on the RIGHT of it
        self.xte = (pm[0] - a[0]) * un - (pm[1] - a[1]) * ue
        if c.shape_ki > 0:
            self._xte_int = clamp(self._xte_int + self.xte * dt, -30.0 / c.shape_ki, 30.0 / c.shape_ki)
        line = math.degrees(math.atan2(ue, un))
        want = line - math.degrees(math.atan2(self.xte, c.shape_lookahead)) - c.shape_ki * self._xte_int
        err = wrap180(want - h)
        if abs(err) > 60.0:
            return self._spin(err)                                     # corner: turn on the spot
        thr = min(c.cruise, c.auto_max) * max(0.3, math.cos(math.radians(err)))
        return self._drive(thr, err)

    # --------------------------------------------------------------- status
    def pop_events(self):
        ev, self.events = self.events, []
        return ev

    def telemetry(self, now):
        """One row for the CSV log: mode, yaw, rate, heading, east, north, home_e, home_n, dist, bearing, gps_age, sog, xte."""
        h = self.est.heading()
        pos = self.pos or (None, None)
        home = self.home or (None, None)
        dist = bearing = None
        if self.home is not None and self.pos is not None:
            dist, bearing = self._dist_bearing()
        age = None if self.pos_time is None else now - self.pos_time

        def r(v, n):
            return None if v is None else round(v, n)
        return [self.mode, r(self.est.yaw % 360.0, 1), r(self.est.rate, 1), r(h, 1), r(pos[0], 2), r(pos[1], 2),
                r(home[0], 2), r(home[1], 2), r(dist, 1), r(bearing, 0), r(age, 1), r(self.sog, 2),
                r(self.xte, 2) if self.mode == "SHAPE" else None]

    def status(self, now):
        h = self.est.heading()
        d = "-"
        b = "-"
        if self.home is not None and self.pos is not None:
            dist, bearing = self._dist_bearing()
            d = "%.1f" % dist
            b = "%.0f" % bearing
        age = "-" if self.pos_time is None else "%.1f" % (now - self.pos_time)
        s = ("mode=%s hdg=%s yaw=%.0f dist=%s brg=%s gps=%s spd=%.1f cal=%d gs=%.2f"
             % (self.mode, "-" if h is None else "%.0f" % h, self.est.yaw % 360.0, d, b, age,
                self.sog, 1 if self.est.calibrated else 0, self.est.scale))
        if self.pos is not None:
            s += " e=%.1f n=%.1f" % self.pos
        if self.home is not None:
            s += " he=%.1f hn=%.1f" % self.home
        if self.mode == "GOTO" and self.goal is not None and self.pos is not None:
            s += " tgt=%.1f" % math.hypot(self.goal[0] - self.pos[0], self.goal[1] - self.pos[1])
        if self.goal is not None:
            s += " ge=%.1f gn=%.1f" % self.goal
        if self.mode == "SHAPE":
            sides = "?" if self.path is None else str(len(self.path) - 1)
            s += " shp=%s side=%d/%s xte=%.1f" % (self.shape[0], self.leg + 1, sides, self.xte)
        return s
