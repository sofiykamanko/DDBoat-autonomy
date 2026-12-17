"""Shared simulated world: the REAL control code (server.Boat + nav.Navigator) driving nav_sim.SimBoat.

Used by viz.py (plain matplotlib window) and viz_web.py (browser page). Standard library only.
"""
from __future__ import print_function
import os
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import nav
import nav_sim
import server


ENV_DEFAULTS = dict(current_e=0.0, current_n=0.0, gps_noise=1.2, gyro_gain=1.0, deadband=0.0)
CFG_KEYS = ("auto_max", "cruise", "kp_heading", "max_steer", "spin_min", "spin_max",
            "arrive_radius", "turn_tol")


class World(object):
    """One simulated boat + the real server.Boat / nav.Navigator driving it."""

    def __init__(self, start=None):
        self.start = start                       # (lat, lon) where the simulated boat floats, or None
        self.env = dict(ENV_DEFAULTS)
        self.lock = threading.Lock()
        self.epoch = 0
        self.busy = True
        self.sim = self.runner = self.boat = None
        self.msgs = []
        self._msg_id = 0
        self.fixes = []
        self._last_fix_t = None
        self.hand_until = 0.0
        self._pump_run = True
        self.build()
        th = threading.Thread(target=self._pump)
        th.daemon = True
        th.start()

    # ---------------------------------------------------------------- life cycle
    def build(self):
        """(Re)create the simulated boat, start the real control code, calibrate the gyro."""
        self.busy = True
        e = self.env
        where = {} if self.start is None else {"lat0": self.start[0], "lon0": self.start[1]}
        sim = nav_sim.SimBoat(heading=0.0, current=(e["current_e"], e["current_n"]), gps_noise_m=e["gps_noise"],
                              gyro_gain=e["gyro_gain"], deadband=e["deadband"], seed=int(time.time()) % 1000,
                              **where)
        runner = nav_sim.SimRunner(sim)
        runner.start()
        boat = server.Boat(sim, sim, nav.Navigator(nav.NavConfig()))
        boat.calib_path = None                       # simulated calibrations are never saved
        boat.verbose = False
        boat.start()
        ok, msg = boat.calibrate_gyro()
        old = (self.runner, self.boat)
        with self.lock:
            self.sim, self.runner, self.boat = sim, runner, boat
            self.epoch += 1
            self.fixes = []
            self._last_fix_t = None
            self.msgs = []
            self._msg_id = 0
            self.hand_until = 0.0
        self.add_msg(msg if ok else "gyro calibration failed: " + msg)
        self.busy = False
        if old[0] is not None:
            old[0].stop()
        if old[1] is not None:
            old[1].stop()

    def add_msg(self, text):
        with self.lock:
            self._msg_id += 1
            self.msgs.append({"id": self._msg_id, "text": text})
            del self.msgs[:-60]

    def _pump(self):
        """Collect messages and GPS fixes from the boat (like a client would)."""
        while self._pump_run:
            time.sleep(0.1)
            boat, sim = self.boat, self.sim
            if boat is None:
                continue
            for ev in boat.pop_events():
                self.add_msg(ev)
            with boat.lock:
                nv = boat.nav
                pt, pos, frame = nv.pos_time, nv.pos, nv.frame
            if pt is not None and pt != self._last_fix_t and pos is not None:
                self._last_fix_t = pt
                lat, lon = frame.to_latlon(*pos)
                with self.lock:
                    self.fixes.append([round(v, 2) for v in sim.frame.to_xy(lat, lon)])
                    del self.fixes[:-40]

    # ---------------------------------------------------------------- inputs
    def command(self, line):
        """A protocol line, exactly as client.py would send it to server.py."""
        if self.busy:
            return
        reply, _ = self.boat.handle_line(line.encode("ascii", "ignore"))
        for r in reply:
            self.add_msg(r[4:] if r.startswith("MSG ") else r)

    def set_env(self, d):
        for k in ENV_DEFAULTS:
            if k in d:
                self.env[k] = float(d[k])
        sim = self.sim
        sim.current = (self.env["current_e"], self.env["current_n"])
        sim.gps_noise = self.env["gps_noise"]
        sim.gyro_gain = self.env["gyro_gain"]
        sim.deadband = self.env["deadband"]

    def hand_turn(self, rate=20.0, seconds=18.0):
        """Somebody turns the boat by hand (clockwise): used for the K (gyro scale) calibration."""
        if self.busy or time.time() < self.hand_until:
            return
        sim = self.sim
        self.hand_until = time.time() + seconds

        def run():
            sim.omega_ext = rate
            time.sleep(seconds)
            sim.omega_ext = 0.0
        th = threading.Thread(target=run)
        th.daemon = True
        th.start()

    # ---------------------------------------------------------------- output
    def state(self):
        with self.lock:
            sim, boat = self.sim, self.boat
            epoch, fixes, msgs = self.epoch, list(self.fixes), list(self.msgs)
        now = time.monotonic()
        with boat.lock:
            nv = boat.nav
            mode, status = nv.mode, nv.status(now)
            hdg = nv.est.heading()
            pos, home, frame = nv.pos, nv.home, nv.frame
            age = None if nv.pos_time is None else now - nv.pos_time
            scale, cal = nv.est.scale, nv.est.calibrated
            dist = bearing = None
            if home is not None and pos is not None:
                dist, bearing = nv._dist_bearing()
            cfg = dict((k, getattr(nv.cfg, k)) for k in CFG_KEYS)
            path, leg, xte = (list(nv.path) if nv.path else None), nv.leg, nv.xte
            goal = nv.goal

        def world(p):
            if p is None or frame is None:
                return None
            lat, lon = frame.to_latlon(*p)
            return [round(v, 2) for v in sim.frame.to_xy(lat, lon)]
        with sim._lock:
            b = {"e": round(sim.e, 2), "n": round(sim.n, 2), "hd": round(sim.heading, 1),
                 "v": round(sim.v, 2), "om": round(sim.omega + sim.omega_ext, 1)}
            cmd = list(sim.cmd)
        return {"epoch": epoch, "busy": self.busy, "mode": mode, "status": status, "boat": b, "cmd": cmd,
                "est": {"hdg": None if hdg is None else round(hdg, 1), "pos": world(pos), "home": world(home),
                        "dist": None if dist is None else round(dist, 1),
                        "bearing": None if bearing is None else round(bearing), "gps_age": None if age is None else round(age, 1),
                        "scale": round(scale, 3), "cal": cal},
                "path": None if path is None else [world(p) for p in path], "leg": leg, "xte": round(xte, 1),
                "goal": world(goal),
                "fixes": fixes, "cfg": cfg, "env": self.env, "msgs": msgs,
                "hand": max(0.0, round(self.hand_until - time.time(), 1))}
