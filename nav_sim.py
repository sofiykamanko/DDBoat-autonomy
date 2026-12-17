"""Tiny boat simulator: lets you test server.py / client.py / nav.py without a boat.

Has the same interface as the real hardware wrappers used by server.py:
    send_arduino_cmd_motor(left, right)
    gyro_z_dps()
    read_gps() -> None or (lat, lon, sog_mps, cog_deg)
Includes inertia, gyro bias + noise, GPS noise (1 Hz) and an optional water current.
"""
from __future__ import print_function
import math
import random
import threading
import time

import nav


class SimBoat(object):
    has_gyro = True
    has_gps = True

    def __init__(self, east=0.0, north=0.0, heading=0.0, lat0=48.2000, lon0=-3.0150, seed=1,
                 gyro_bias_dps=-3.9, gyro_noise_dps=0.3, gps_noise_m=1.2, current=(0.0, 0.0),
                 vmax=2.0, omega_max=100.0, tau_v=1.5, tau_w=0.6, deadband=0, gyro_gain=1.0):
        self.frame = nav.LocalFrame(lat0, lon0)
        self.rng = random.Random(seed)
        self.e, self.n = east, north
        self.heading = heading % 360.0          # true compass heading, clockwise from north
        self.bias = gyro_bias_dps
        self.gyro_noise = gyro_noise_dps
        self.gps_noise = gps_noise_m
        self.current = current
        self.vmax, self.omega_max, self.tau_v, self.tau_w = vmax, omega_max, tau_v, tau_w
        self.deadband = deadband              # |command| below this does nothing (stiction / ESC dead zone)
        self.gyro_gain = gyro_gain            # gyro reads gain * true rate (negative = inverted sign)
        self.omega_ext = 0.0                  # rate imposed from outside, e.g. somebody turning the boat by hand
        self.v = 0.0
        self.omega = 0.0
        self.cmd = (0, 0)
        self.t = 0.0
        self._next_gps = 1.0
        self._lock = threading.Lock()

    # --- "Arduino"
    def send_arduino_cmd_motor(self, left, right):
        with self._lock:
            self.cmd = (nav.clamp(left, -255, 255), nav.clamp(right, -255, 255))

    # --- physics
    def step(self, dt):
        with self._lock:
            l, r = [0 if abs(c) < self.deadband else c for c in self.cmd]
            self.v += (self.vmax * (l + r) / 510.0 - self.v) * min(1.0, dt / self.tau_v)
            self.omega += (self.omega_max * (l - r) / 255.0 - self.omega) * min(1.0, dt / self.tau_w)
            self.heading = (self.heading + (self.omega + self.omega_ext) * dt) % 360.0
            h = math.radians(self.heading)
            self.e += (self.v * math.sin(h) + self.current[0]) * dt
            self.n += (self.v * math.cos(h) + self.current[1]) * dt
            self.t += dt

    # --- sensors
    def gyro_z_dps(self):
        with self._lock:
            return (self.omega + self.omega_ext) * self.gyro_gain + self.bias + self.rng.gauss(0.0, self.gyro_noise)

    def read_gps(self):
        with self._lock:
            if self.t < self._next_gps:
                return None
            self._next_gps += 1.0
            h = math.radians(self.heading)
            ve = self.v * math.sin(h) + self.current[0]
            vn = self.v * math.cos(h) + self.current[1]
            sog = math.hypot(ve, vn)
            if sog < 0.3:
                cog = self.rng.uniform(0.0, 360.0)      # receivers report garbage when still
            else:
                cog = (math.degrees(math.atan2(ve, vn)) + self.rng.gauss(0.0, 2.0 + 1.0 / sog)) % 360.0
            lat, lon = self.frame.to_latlon(self.e + self.rng.gauss(0.0, self.gps_noise),
                                            self.n + self.rng.gauss(0.0, self.gps_noise))
            return (lat, lon, sog + self.rng.gauss(0.0, 0.05), cog)

    # --- helpers
    def position(self):
        return (self.e, self.n)


class SimRunner(threading.Thread):
    """Steps a SimBoat in real time (50 Hz), used by `server.py --sim`."""

    def __init__(self, boat):
        threading.Thread.__init__(self)
        self.daemon = True
        self.boat = boat
        self.running = True

    def run(self):
        last = time.monotonic()
        while self.running:
            time.sleep(0.02)
            now = time.monotonic()
            self.boat.step(now - last)
            last = now

    def stop(self):
        self.running = False
