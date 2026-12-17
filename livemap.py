"""Live map of the REAL boat -- started by client.py --map, do not run it alone.

client.py forwards every line it gets from the boat ("ST ..." status, "MSG ...") on our stdin.
We draw: the boat (triangle pointing where it thinks it heads), its GPS trail, home, and the
planned shape. Keys pressed in this window are written to stdout, one per line, and client.py
handles them exactly like keys typed in the terminal (so you can drive from either window).
"""
from __future__ import print_function
import math
import os
import queue
import sys
import threading

import matplotlib
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.patches import Circle, Polygon

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import nav
from plot_log import PATH_RE, smooth

MODE_COLOR = {"IDLE": "#7b8794", "MANUAL": "#1c5a96", "GO": "#1d6b43", "TURN": "#8a5a00",
              "HOME": "#55238f", "SPINTEST": "#8f2457", "SHAPE": "#0f7d7d", "GOTO": "#c0392b"}
KEYS = set("wsadcgjluhbzky123qt")


def parse_status(line):
    d = {}
    for tok in line.split()[1:]:
        if "=" in tok:
            k, v = tok.split("=", 1)
            d[k] = v
    return d


def num(d, k):
    try:
        return float(d.get(k))
    except (TypeError, ValueError):
        return None


class LiveMap(object):
    def __init__(self):
        self.q = queue.Queue()
        self.st = {}
        self.trail = []
        self.path = None
        self.msgs = []
        self.view = None
        threading.Thread(target=self._reader, daemon=True).start()

    def _reader(self):
        for line in sys.stdin:
            self.q.put(line.rstrip("\n"))
        self.q.put(None)                          # client gone

    def send_key(self, k):
        try:
            sys.stdout.write(k + "\n")
            sys.stdout.flush()
        except (IOError, OSError):
            pass

    def on_key(self, ev):
        if not ev.key:
            return
        k = ev.key.lower()
        if k in (" ", "space"):
            self.send_key("space")
        elif len(k) == 1 and k in KEYS:
            self.send_key(k)

    def build(self):
        for name in [n for n in matplotlib.rcParams if n.startswith("keymap.")]:
            matplotlib.rcParams[name] = []
        self.fig = plt.figure(figsize=(9.5, 8))
        self.fig.canvas.manager.set_window_title("DDBoat - live map")
        self.ax = self.fig.add_axes([0.08, 0.27, 0.88, 0.68])
        self.ax.set_facecolor("#dcebf7")
        self.ax.grid(True, color="#8fb4d3", alpha=0.5)
        self.ax.set_aspect("equal", adjustable="box")
        self.ax.set_xlabel("east, m", fontsize=8)
        self.ax.tick_params(labelsize=8)
        (self.l_raw,) = self.ax.plot([], [], ".", color="#2f7fc1", ms=3, alpha=0.35, zorder=2)
        (self.l_trail,) = self.ax.plot([], [], "-", color="#2f7fc1", lw=2, zorder=3)
        (self.l_path,) = self.ax.plot([], [], "--o", color="#0f9d58", lw=2, ms=3, alpha=0.8, zorder=2)
        (self.l_home_line,) = self.ax.plot([], [], ":", color="#7a3fb5", lw=1.5, zorder=2)
        (self.goal_mark,) = self.ax.plot([], [], "*", color="#c0392b", ms=16, zorder=5)
        self.home_mark = self.ax.plot([], [], "P", color="#7a3fb5", ms=12, zorder=4)[0]
        self.c_home = Circle((0, 0), 4.0, fill=False, ec="#7a3fb5", ls="--", visible=False, zorder=2)
        self.ax.add_patch(self.c_home)
        self.boat = Polygon([[0, 0]] * 4, closed=True, fc="#1f4e79", ec="white", lw=0.8, zorder=6, visible=False)
        self.ax.add_patch(self.boat)
        self.t_mode = self.fig.text(0.08, 0.965, "waiting for the boat ...", fontsize=15, fontweight="bold")
        self.t_info = self.fig.text(0.08, 0.215, "", fontsize=9.5, family="monospace", va="top")
        self.t_msgs = self.fig.text(0.08, 0.13, "", fontsize=8.5, family="monospace", va="top", color="#333")
        self.fig.text(0.96, 0.965, "keys work here too: W/S/A/D, SPACE stop, G, J/L, U, H, B, T, 1/2/3, Q",
                      fontsize=8, ha="right", color="#555")
        self.fig.canvas.mpl_connect("key_press_event", self.on_key)
        self.anim = FuncAnimation(self.fig, self.update, interval=200, cache_frame_data=False)

    def handle(self, line):
        if line.startswith("ST "):
            self.st = parse_status(line)
            e, n = num(self.st, "e"), num(self.st, "n")
            if e is not None and (not self.trail or self.trail[-1] != (e, n)):
                self.trail.append((e, n))
                del self.trail[:-3000]
        elif line.startswith("MSG "):
            text = line[4:]
            self.msgs = (self.msgs + [text])[-5:]
            m = PATH_RE.search(text.replace(",", " "))
            if m:
                pts = nav.shape_points(m.group(1), float(m.group(2)))
                self.path = nav.shape_to_world(pts, (float(m.group(3)), float(m.group(4))), float(m.group(5)))

    def update(self, _=None):
        while True:
            try:
                line = self.q.get_nowait()
            except queue.Empty:
                break
            if line is None:
                plt.close(self.fig)
                return []
            self.handle(line)
        st = self.st
        mode = st.get("mode", "?")
        if st:
            self.t_mode.set_text(mode)
            self.t_mode.set_color(MODE_COLOR.get(mode, "#333"))
        e, n, he, hn = num(st, "e"), num(st, "n"), num(st, "he"), num(st, "hn")
        hdg = num(st, "hdg")
        pts = list(self.trail[::3])
        if self.trail:
            xs, ys = [p[0] for p in self.trail], [p[1] for p in self.trail]
            self.l_raw.set_data(xs, ys)                       # raw GPS points (jump by meters)
            self.l_trail.set_data(smooth(xs), smooth(ys))     # smoothed trail
        if self.path:
            self.l_path.set_data([p[0] for p in self.path], [p[1] for p in self.path])
            pts += self.path
        ge, gn = num(st, "ge"), num(st, "gn")
        if ge is not None:
            self.goal_mark.set_data([ge], [gn])
            pts.append((ge, gn))
        if he is not None:
            self.home_mark.set_data([he], [hn])
            self.c_home.set_center((he, hn))
            self.c_home.set_visible(True)
            pts.append((he, hn))
            if mode == "HOME" and e is not None:
                self.l_home_line.set_data([e, he], [n, hn])
            else:
                self.l_home_line.set_data([], [])
        if e is not None:
            pts.append((e, n))
            self.fit(pts)
            sc = self.view[2] / 25.0 * 1.3
            a = math.radians(hdg if hdg is not None else 0.0)
            hull = [(0, 2.2), (1.2, -1.6), (0, -0.8), (-1.2, -1.6)]
            self.boat.set_xy([(e + (x * math.cos(a) + y * math.sin(a)) * sc,
                               n + (-x * math.sin(a) + y * math.cos(a)) * sc) for x, y in hull])
            self.boat.set_facecolor("#1f4e79" if hdg is not None else "#9aa5b1")
            self.boat.set_visible(True)
        info = "heading %s   GPS age %s s   speed %s m/s   home %s m" % (
            st.get("hdg", "-"), st.get("gps", "-"), st.get("spd", "-"), st.get("dist", "-"))
        if mode == "GOTO":
            info += "\ntarget %s m away (red star)" % st.get("tgt", "-")
        if mode == "SHAPE":
            info += "\n%s  side %s  off the line %s m" % (st.get("shp", "?"), st.get("side", "?"), st.get("xte", "-"))
        if st.get("cal") == "0":
            info += "\ngyro NOT calibrated: press Z with the boat still"
        if hdg is None and st:
            info += "\nheading unknown until the boat moves (grey boat): drive a few seconds with G"
        self.t_info.set_text(info)
        self.t_msgs.set_text("\n".join(m[:95] for m in self.msgs))
        return []

    def fit(self, pts):
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        cx, cy = (max(xs) + min(xs)) / 2.0, (max(ys) + min(ys)) / 2.0
        half = max(max(xs) - min(xs), max(ys) - min(ys), 30.0) / 2.0 + 5.0
        if self.view is None:
            self.view = [cx, cy, half]
        k = 0.2
        self.view = [self.view[0] + k * (cx - self.view[0]), self.view[1] + k * (cy - self.view[1]),
                     self.view[2] + k * (half - self.view[2])]
        x, y, h = self.view
        self.ax.set_xlim(x - h, x + h)
        self.ax.set_ylim(y - h, y + h)


def main():
    m = LiveMap()
    m.build()
    plt.show()


if __name__ == "__main__":
    main()
