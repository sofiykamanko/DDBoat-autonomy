"""Offline tests of nav.py on the simulated boat (virtual time, runs in seconds).

    python3 test_nav.py
"""
from __future__ import print_function
import math
import sys
import time

import nav
import nav_sim


class World(object):
    """Runs boat + navigator in virtual time, like the server threads do in real time."""

    def __init__(self, boat, navigator, calibrate=True):
        self.boat, self.nav, self.t = boat, navigator, 0.0
        self._next_ctl = 0.0
        if calibrate:
            samples = []
            for i in range(100):
                boat.step(0.02)
                samples.append(boat.gyro_z_dps())
                self.t += 0.02
            navigator.est.set_bias(sum(samples) / len(samples))

    def run(self, seconds, dt=0.02, gps=True, until=None):
        end = self.t + seconds
        while self.t < end:
            self.boat.step(dt)
            self.nav.on_gyro(self.boat.gyro_z_dps(), dt)
            fix = self.boat.read_gps()
            if fix and gps:
                self.nav.on_gps(fix[0], fix[1], fix[2], fix[3], self.t)
            if self.t >= self._next_ctl:
                l, r = self.nav.step(self.t)
                self.boat.send_arduino_cmd_motor(l, r)
                self._next_ctl += 0.1
            self.t += dt
            if until and until():
                break
        return self.t


def hdiff(a, b):
    return abs(nav.wrap180(a - b))


def home_world(b, n):
    """Navigator home point expressed in the simulator world frame."""
    lat, lon = n.frame.to_latlon(*n.home)
    return b.frame.to_xy(lat, lon)


def fresh(seed=1, **kw):
    b = nav_sim.SimBoat(seed=seed, **kw)
    n = nav.Navigator()
    return b, n, World(b, n)


FAILED = []


def check(name, cond, info=""):
    print("%-58s %s %s" % (name, "ok  " if cond else "FAIL", info))
    if not cond:
        FAILED.append(name)


def test_turns():
    for seed, start, delta in ((1, 40.0, 90), (2, 200.0, -90), (3, 10.0, 180), (4, 300.0, -45)):
        b, n, w = fresh(seed, heading=start)
        h0 = b.heading
        ok, msg = n.command_turn(delta, w.t)
        w.run(40, until=lambda: n.mode == "IDLE")
        err = nav.wrap180(b.heading - (h0 + delta))
        check("TURN %+4d deg from %3.0f" % (delta, start), n.mode == "IDLE" and abs(err) < 10,
              "(error %+.1f deg, %.1f s)" % (err, w.t))


def test_go_straight():
    b, n, w = fresh(5, heading=75.0, current=(0.05, -0.03))
    h0 = b.heading
    n.command_go(90, w.t)
    w.run(60)
    drift = nav.wrap180(b.heading - h0)
    dist = math.hypot(*b.position())
    check("GO 60 s keeps heading (current 0.06 m/s)", abs(drift) < 8 and dist > 20,
          "(heading drift %+.1f deg, moved %.0f m)" % (drift, dist))


def mission(seed, start_heading, legs, current=(0.0, 0.0), cog_first=True):
    """Drive some legs (GO secs / TURN deg), then HOME. Returns distance to origin at the end."""
    b, n, w = fresh(seed, heading=start_heading, current=current)
    w.run(5)                                  # sit still, auto-home gets averaged
    for kind, val in legs:
        if kind == "go":
            n.command_go(90, w.t)
            w.run(val)
        else:
            n.command_turn(val, w.t)
            w.run(40, until=lambda: n.mode == "IDLE")
    n.command_stop()
    w.run(3)
    hw = home_world(b, n)
    start_dist = math.hypot(b.e - hw[0], b.n - hw[1])
    ok, msg = n.command_home(w.t)
    t0 = w.t
    w.run(400, until=lambda: n.mode == "IDLE")
    return b, n, ok, msg, start_dist, math.hypot(b.e - hw[0], b.n - hw[1]), w.t - t0


def test_home():
    cases = [
        ("out, left turn, out, HOME", 11, 40.0, [("go", 25), ("turn", -90), ("go", 20)], (0, 0)),
        ("out, right turn, out, HOME", 12, 220.0, [("go", 30), ("turn", 90), ("go", 25)], (0, 0)),
        ("straight out 60 s, HOME (home is behind)", 13, 100.0, [("go", 60)], (0, 0)),
        ("out + current 0.1 m/s, HOME", 14, 10.0, [("go", 40), ("turn", 120), ("go", 20)], (0.07, -0.07)),
    ]
    for name, seed, hd, legs, cur in cases:
        b, n, ok, msg, d0, d1, dt = mission(seed, hd, legs, cur)
        check("HOME: " + name, ok and n.mode == "IDLE" and d1 < n.cfg.arrive_radius + 3.0,
              "(%.0f m away -> %.1f m from home, %.0f s)" % (d0, d1, dt))


def test_home_without_course():
    """Boat was moved by hand (no GPS course known yet), HOME must find a course by itself."""
    b, n, w = fresh(21, heading=200.0, east=30.0, north=40.0)
    w.run(25)                                 # auto-home = where the boat sat for the first seconds
    hw = home_world(b, n)
    b.e, b.n = 30.0 + 25.0, 40.0 - 25.0       # ...then it is carried away
    w.run(2)
    n.est.offset = None                       # course unknown
    ok, msg = n.command_home(w.t)
    w.run(400, until=lambda: n.mode == "IDLE")
    d1 = math.hypot(b.e - hw[0], b.n - hw[1])
    check("HOME with unknown heading (finds course by itself)", ok and n.mode == "IDLE" and d1 < 7.0,
          "(%.1f m from home)" % d1)


def test_safety():
    b, n, w = fresh(31, heading=0.0)
    w.run(5)
    n.command_go(90, w.t)
    w.run(30)
    n.command_stop()
    w.run(2)
    ok, msg = n.command_home(w.t)
    w.run(10)
    w.run(10, gps=False)                      # GPS disappears while going home
    check("HOME stops by itself when GPS is lost", n.mode == "IDLE" and b.cmd == (0, 0) and
          any("GPS lost" in e for e in n.events), "(events: %s)" % n.events[-1:])

    b2 = nav_sim.SimBoat(seed=32)
    n2 = nav.Navigator()
    ok, msg = n2.command_turn(90, 0.0)
    check("TURN refused before gyro calibration", not ok, "(%s)" % msg)
    n3 = nav.Navigator(has_gyro=False)
    ok, msg = n3.command_go(80, 0.0)
    check("GO refused without gyro", not ok, "(%s)" % msg)
    n4 = nav.Navigator()
    n4.est.set_bias(0.0)
    ok, msg = n4.command_home(0.0)
    check("HOME refused without GPS fix", not ok, "(%s)" % msg)


def test_home_does_not_follow_drift():
    b, n, w = fresh(51, heading=0.0, current=(0.15, 0.0))     # idle boat drifting at 0.15 m/s
    w.run(120)
    hw = home_world(b, n)
    d = math.hypot(b.e - hw[0], b.n - hw[1])
    check("auto-home stays at the start while the idle boat drifts", d > 12.0 and abs(hw[0]) < 6.0,
          "(boat drifted %.0f m, home x=%.1f m)" % (d, hw[0]))


def test_rmc_parsing():
    import server
    ok = server.parse_rmc("$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6A")
    check("RMC parsing (valid fix, GP talker)", ok is not None and abs(ok[0] - 48.11730) < 1e-4 and
          abs(ok[1] - 11.51667) < 1e-4 and abs(ok[2] - 22.4 * nav.KNOT) < 1e-6 and ok[3] == 84.4, "(%s)" % (ok,))
    west = server.parse_rmc("$GNRMC,092751.000,A,4825.1543,N,00428.1627,W,0.50,181.2,210126,,,A*5C")
    check("RMC parsing (GN talker, west longitude negative)", west is not None and west[1] < -4.4 and abs(west[0] - 48.4192) < 1e-3,
          "(%s)" % (west,))
    check("RMC with status V is rejected", server.parse_rmc("$GPRMC,123519,V,,,,,,,230394,,N*53") is None)
    check("RMC without course keeps position, cog=None",
          server.parse_rmc("$GPRMC,123519,A,4807.038,N,01131.000,E,0.0,,230394,,A*00")[3] is None)
    check("non-RMC sentence ignored", server.parse_rmc("$GPGLL,4807.038,N,01131.000,E,123519,A*2D") is None)


def turn_true_error(b, n, w, delta):
    """Ask for a TURN of `delta` deg and return (true turned angle error, finished by itself?)."""
    h0 = b.heading
    n.command_turn(delta, w.t)
    w.run(40, until=lambda: n.mode == "IDLE")
    done = any("turn done" in e for e in n.events)
    return nav.wrap180(b.heading - (h0 + delta)), done


def test_scale_calibration():
    # gyro reads only 80 % of the true rate -> a "90 deg" turn would really be 112 deg
    b, n, w = fresh(61, heading=30.0, gyro_gain=0.8)
    err0, done0 = turn_true_error(b, n, w, 90)
    n.events = []
    ok, msg = n.toggle_scale_cal()                      # start
    b.omega_ext = 20.0                                  # somebody turns the boat by hand, 20 deg/s ...
    w.run(18.0)                                         # ... for one full turn (360 deg)
    b.omega_ext = 0.0
    w.run(0.5)
    ok2, msg2 = n.toggle_scale_cal()                    # finish
    err1, done1 = turn_true_error(b, n, w, 90)
    check("gyro scale: wrong gain gives a wrong turn before calibration", abs(err0) > 12, "(error %+.0f deg)" % err0)
    check("gyro scale: 360 deg by hand -> scale 1.25", ok and ok2 and abs(n.est.scale - 1.25) < 0.04,
          "(scale %.3f)" % n.est.scale)
    check("gyro scale: turn is accurate after calibration", done1 and abs(err1) < 8, "(error %+.1f deg)" % err1)
    check("gyro scale: calibration flagged for saving", n.calib_changed)

    # inverted gyro sign is fixed by the same procedure
    b, n, w = fresh(62, heading=0.0, gyro_gain=-1.0)
    n.toggle_scale_cal()
    b.omega_ext = 20.0
    w.run(18.0)
    b.omega_ext = 0.0
    w.run(0.5)
    ok, msg = n.toggle_scale_cal()
    err, done = turn_true_error(b, n, w, -90)
    check("gyro scale: inverted gyro sign gets corrected", ok and n.est.scale < -0.9 and done and abs(err) < 8,
          "(scale %.2f, error %+.1f deg)" % (n.est.scale, err))

    # not a full turn -> rejected, nothing changes
    b, n, w = fresh(63, heading=0.0)
    n.toggle_scale_cal()
    b.omega_ext = 20.0
    w.run(4.0)
    b.omega_ext = 0.0
    ok, msg = n.toggle_scale_cal()
    check("gyro scale: partial turn is rejected", not ok and n.est.scale == 1.0, "(%s)" % msg[:50])


def test_spin_autotune():
    # propellers do nothing below 50: the default spin_min=45 can not turn this boat
    b, n, w = fresh(71, heading=10.0, deadband=50)
    err0, done0 = turn_true_error(b, n, w, 90)
    check("spin: stock spin_min=45 cannot turn a boat with a dead zone", not done0,
          "(events: %s)" % n.events[-1:])
    n.events = []
    ok, msg = n.command_spintest(w.t)
    w.run(60, until=lambda: n.mode == "IDLE")
    check("spin test finds the dead zone (spin_min 55..65)", ok and 55 <= n.cfg.spin_min <= 65 and n.calib_changed,
          "(spin_min=%d spin_max=%d)" % (n.cfg.spin_min, n.cfg.spin_max))
    n.events = []
    err1, done1 = turn_true_error(b, n, w, 90)
    check("spin: TURN works after the spin test", done1 and abs(err1) < 10, "(error %+.1f deg)" % err1)

    b, n, w = fresh(72, heading=0.0, gyro_gain=-1.0)
    n.command_spintest(w.t)
    w.run(60, until=lambda: n.mode == "IDLE")
    check("spin test reports a wrong rotation direction and changes nothing",
          any("WRONG DIRECTION" in e for e in n.events) and n.cfg.spin_min == 45, "")

    b, n, w = fresh(73, heading=0.0, vmax=2.0, omega_max=0.0)
    n.command_spintest(w.t)
    w.run(60, until=lambda: n.mode == "IDLE")
    check("spin test says so when the boat does not turn at all",
          any("did not turn" in e for e in n.events) and not n.calib_changed, "")


def test_set_and_calib_roundtrip():
    n = nav.Navigator()
    ok1, m1 = n.set_param("spin_min", "60")
    ok2, m2 = n.set_param("kp_heading", "0.8")
    ok3, m3 = n.set_param("no_such_thing", "1")
    ok4, m4 = n.set_param("spin_min", "abc")
    ok5, m5 = n.set_param("_t_start", "1")
    check("SET: known parameters change, bad ones are refused",
          ok1 and ok2 and not ok3 and not ok4 and not ok5 and n.cfg.spin_min == 60 and n.cfg.kp_heading == 0.8,
          "(%s | %s | %s)" % (m3, m4, m5))
    n.set_param("gyro_scale", "1.07")
    cal = n.get_calib()
    n2 = nav.Navigator()
    n2.apply_calib(cal)
    check("calibration save/load round trip", abs(n2.est.scale - 1.07) < 1e-9 and n2.cfg.spin_min == 60 and
          not n2.calib_changed, "(%s)" % cal)


def test_log_and_calib_files():
    import tempfile, shutil, time, os, json
    import server
    d = tempfile.mkdtemp()
    try:
        b = nav_sim.SimBoat(seed=81)
        runner = nav_sim.SimRunner(b)
        runner.start()
        boat = server.Boat(b, b, nav.Navigator())
        boat.calib_path = os.path.join(d, "nav_calib.json")
        boat.open_log(os.path.join(d, "logs"))
        boat.start()
        boat.nav.set_param("spin_min", "58")                 # marks calibration as changed
        time.sleep(1.8)
        boat.stop()
        runner.stop()
        logs = os.listdir(os.path.join(d, "logs"))
        rows = open(os.path.join(d, "logs", logs[0])).read().splitlines() if logs else []
        saved = json.load(open(boat.calib_path)) if os.path.exists(boat.calib_path) else {}
        check("telemetry CSV is written (header + ~10 rows/s)", len(rows) >= 12 and rows[0].startswith("t,mode,left,right"),
              "(%d lines)" % len(rows))
        check("calibration JSON is written when it changes", saved.get("spin_min") == 58, "(%s)" % saved)
    finally:
        shutil.rmtree(d, ignore_errors=True)


def test_limits():
    b, n, w = fresh(41, heading=0.0)
    w.run(5)
    mx = [0]
    n.command_go(255, w.t)                    # asks for full power: must be capped
    for i in range(50):
        w.run(0.1)
        mx[0] = max(mx[0], abs(b.cmd[0]), abs(b.cmd[1]))
    check("autonomous commands capped by auto_max (%d)" % n.cfg.auto_max, mx[0] <= n.cfg.auto_max,
          "(max seen %d)" % mx[0])


def seg_dist(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    l2 = dx * dx + dy * dy
    t = 0.0 if l2 == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def draw_shape(kind, size, seed, current=(0.0, 0.0), known=True, heading=30.0, **kw):
    """Returns (ok, finished, max / mean distance of the TRUE track to the planned shape, end distance)."""
    b, n, w = fresh(seed, heading=heading, current=current, **kw)
    w.run(5)
    if known:                                 # course already known (boat was driven a bit before)
        n.command_go(80, w.t)
        w.run(8)
        n.command_stop()
        w.run(4)
    else:
        n.est.offset = None
    ok, msg = n.command_shape(kind, size, w.t)
    track = []
    t0 = w.t
    while n.mode == "SHAPE" and w.t - t0 < 400:
        w.run(0.5)
        track.append((b.e, b.n))
    if not ok or not n.path:
        return ok, False, 99.0, 99.0, 99.0
    pw = []
    for p in n.path:
        lat, lon = n.frame.to_latlon(*p)
        pw.append(b.frame.to_xy(lat, lon))
    ds = [min(seg_dist(q, pw[i], pw[i + 1]) for i in range(len(pw) - 1)) for q in track]
    done = n.mode == "IDLE" and any("done" in e for e in n.events)
    return ok, done, max(ds), sum(ds) / len(ds), math.hypot(b.e - pw[0][0], b.n - pw[0][1])


def test_shapes():
    cases = [("square", 20, 61, (0.0, 0.0), True), ("triangle", 20, 62, (0.0, 0.0), True),
             ("circle", 20, 63, (0.0, 0.0), True),
             ("square", 20, 64, (0.15, 0.05), True), ("triangle", 20, 65, (-0.1, 0.12), True),
             ("circle", 20, 66, (0.15, 0.05), True),
             ("square", 15, 67, (0.12, 0.0), False), ("circle", 30, 68, (0.0, -0.12), False)]
    for kind, size, seed, cur, known in cases:
        ok, done, mx, mean, end = draw_shape(kind, size, seed, cur, known)
        wind = "drift %.2f m/s" % math.hypot(*cur) if any(cur) else "calm"
        check("SHAPE %s %d m, %s%s" % (kind, size, wind, "" if known else ", course unknown"),
              ok and done and mx < 4.0 and mean < 1.5 and end < 5.0,
              "(off the line max %.1f / mean %.1f m, ends %.1f m from start)" % (mx, mean, end))
    # bad GPS (3 m noise) on a small circle: one noisy fix must not skip the last short sides
    for seed in (71, 72, 73):
        ok, done, mx, mean, end = draw_shape("circle", 12, seed, (0.1, 0.03), gps_noise_m=3.0)
        check("SHAPE circle 12 m, noisy GPS (3 m), seed %d" % seed, ok and done and mean < 2.0 and end < 6.0,
              "(off the line mean %.1f m, ends %.1f m from start)" % (mean, end))


def test_shape_safety():
    import server
    n = nav.Navigator()
    n.est.set_bias(0.0)
    ok, msg = n.command_shape("square", 20, 0.0)
    check("SHAPE refused without GPS fix", not ok, "(%s)" % msg)
    ok, msg = n.command_shape("star", 20, 0.0)
    check("SHAPE refuses an unknown shape", not ok, "(%s)" % msg)

    b, n, w = fresh(69, heading=0.0)
    w.run(5)
    ok, msg = n.command_shape("circle", 20, w.t)
    w.run(10)
    w.run(10, gps=False)
    check("SHAPE stops by itself when GPS is lost", ok and n.mode == "IDLE" and b.cmd == (0, 0) and
          any("GPS lost" in e for e in n.events), "(events: %s)" % n.events[-1:])

    sim = nav_sim.SimBoat(seed=70)
    boat = server.Boat(sim, sim, nav.Navigator())
    boat.calib_path = None
    boat.verbose = False
    boat.nav.est.set_bias(0.0)
    boat.nav.on_gps(48.2, -3.0, 0.0, None, time.monotonic())
    reply, _ = boat.handle_line(b"SHAPE triangle 12")
    started = boat.nav.mode == "SHAPE" and boat.nav.shape == ("triangle", 12.0)
    boat.client_lost()
    check("SHAPE over the protocol, keeps going if the laptop disconnects",
          started and boat.nav.mode == "SHAPE", "(%s)" % reply)
    reply, _ = boat.handle_line(b"S")
    reply, _ = boat.handle_line(b"SHAPE hexagon")
    check("refused SHAPE leaves the motors stopped", boat.nav.mode == "IDLE", "(%s)" % reply)


def test_coordinates():
    a = nav.parse_latlon("48.19912, -3.01478")
    b = nav.parse_latlon("48\u00b011'56.8\"N 3\u00b000'53.2\"W")
    check("Google Maps coordinates: decimal and deg/min/sec", abs(a[0] - 48.19912) < 1e-9 and abs(a[1] + 3.01478) < 1e-9
          and abs(b[0] - 48.199111) < 1e-5 and abs(b[1] + 3.014778) < 1e-5, "(%s %s)" % (a, b))
    f = nav.LocalFrame(48.2, -3.015)
    lat, lon = 48.2012, -3.0131
    x, y = f.to_xy(lat, lon)
    r, ly, lx = nav.EARTH_R, math.radians(lat), math.radians(lon)
    bx = r * math.cos(ly) * math.sin(lx - math.radians(-3.015))       # formula from the board
    by = r * math.sin(ly - math.radians(48.2))
    back = f.to_latlon(x, y)
    check("local x/y = course formula, and back to lat/lon", abs(x - bx) < 1e-9 and abs(y - by) < 1e-9 and
          abs(back[0] - lat) < 1e-10 and abs(back[1] - lon) < 1e-10, "(x %.2f m, y %.2f m)" % (x, y))


def test_goto():
    for seed, start, cur, back in ((81, 250.0, (0.0, 0.0), True), (82, 10.0, (0.12, -0.05), True),
                                   (83, 120.0, (0.0, 0.1), False)):
        b, n, w = fresh(seed, heading=start, current=cur)
        w.run(6)
        hw = home_world(b, n)
        tgt = b.frame.to_latlon(70.0, 90.0)                  # 114 m away, north-east
        ok, msg = n.command_goto(tgt[0], tgt[1], w.t, back)
        reached = [None]

        def watch():
            if reached[0] is None and any("arrived at the target" in e for e in n.events):
                reached[0] = math.hypot(b.e - 70.0, b.n - 90.0)
            return n.mode == "IDLE"
        w.run(900, until=watch)
        end_home = math.hypot(b.e - hw[0], b.n - hw[1])
        good = ok and reached[0] is not None and reached[0] < 7.0 and n.mode == "IDLE"
        if back:
            good = good and end_home < 7.0
        check("GOTO 114 m%s, start heading %.0f, drift %.2f m/s" % (" and back" if back else "", start,
                                                                   math.hypot(*cur)), good,
              "(at target %s m, end %.1f m from home)" % ("-" if reached[0] is None else "%.1f" % reached[0], end_home))
    n2 = nav.Navigator()
    n2.est.set_bias(0.0)
    ok, msg = n2.command_goto(48.2, -3.0, 0.0)
    check("GOTO refused without GPS fix", not ok, "(%s)" % msg)
    b, n, w = fresh(84)
    w.run(5)
    ok, msg = n.command_goto(-3.015, 48.2, w.t)               # lat and lon swapped
    check("GOTO refuses a target kilometres away (swapped lat/lon)", not ok, "(%s)" % msg[:60])


if __name__ == "__main__":
    test_turns()
    test_go_straight()
    test_home()
    test_home_without_course()
    test_safety()
    test_home_does_not_follow_drift()
    test_rmc_parsing()
    test_scale_calibration()
    test_spin_autotune()
    test_set_and_calib_roundtrip()
    test_log_and_calib_files()
    test_limits()
    test_shapes()
    test_shape_safety()
    test_coordinates()
    test_goto()
    print("\n%s" % ("ALL OK" if not FAILED else "FAILED: %s" % FAILED))
    sys.exit(1 if FAILED else 0)
