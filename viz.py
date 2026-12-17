"""Simulated boat in a plain matplotlib window -- fully local, no browser, no network.

    python3 viz.py [--set kp_heading=0.8 --set spin_min=60 ...]

Click on the window once, then use the SAME keys as client.py:
    W/S gas, A/D turn, C center, SPACE stop
    G straight, J/L turn left/right, U u-turn, H home, B set home here
    1 / 2 / 3 draw a square / triangle / circle starting here (--size meters)
    T         go to --target "lat, lon" and come back (with --start "lat, lon" the boat floats there)
    Z gyro bias, K gyro scale (turn the boat by hand), Y spin test
Behind the window runs the real server.Boat + nav.Navigator on a simulated boat (simworld.py), so
this is what nav.py will do on the water -- with a made-up boat. Sliders change the "water".
"""
from __future__ import print_function
import argparse
import math
import queue
import threading
import time

import matplotlib
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.patches import Circle, Polygon
from matplotlib.widgets import Button, Slider

import simworld

STEP, MAXV = 25, 200
MODE_COLOR = {"IDLE": "#7b8794", "MANUAL": "#1c5a96", "GO": "#1d6b43", "TURN": "#8a5a00",
              "HOME": "#55238f", "SPINTEST": "#8f2457", "SHAPE": "#0f7d7d", "GOTO": "#c0392b"}


def mix(throttle, turn, max_speed):
    left, right = throttle + turn, throttle - turn
    biggest = max(abs(left), abs(right), max_speed)
    return int(left * max_speed / biggest), int(right * max_speed / biggest)


class App(object):
    def __init__(self, sets=(), size=20.0, start=None, target=None):
        self.size = size
        self.start, self.target = start, target
        self.world = None
        self.throttle = self.turn = 0
        self.manual = False
        self.angle, self.cruise = 90, 80
        self.q = queue.Queue()
        self.worker_run = True
        self.view = [0.0, 0.0, 25.0]            # center east, center north, half height in meters
        self.trail, self.epoch, self.log = [], -1, []
        self.sets = list(sets)
        self.building = True
        threading.Thread(target=self._worker, daemon=True).start()
        threading.Thread(target=self._build, daemon=True).start()

    # ------------------------------------------------------------- world / commands
    def _build(self):
        self.building = True
        if self.world is None:
            self.world = simworld.World(self.start)
        else:
            self.world.build()
        for item in self.sets:
            k, _, v = item.partition("=")
            self.world.command("SET %s %s" % (k.strip(), v.strip()))
        self.building = False

    def send(self, line):
        self.q.put(line)

    def _worker(self):
        """Commands go through one queue so their order is kept and the window never freezes."""
        while self.worker_run:
            try:
                line = self.q.get(timeout=0.2)
            except queue.Empty:
                continue
            if self.world is not None and not self.building:
                try:
                    self.world.command(line)
                except Exception as e:                     # never let one bad command kill the worker
                    print("command error: %s" % e)

    def press(self, k):
        """Same key logic as client.py."""
        k = k.lower()
        if k in ("w", "s", "a", "d", "c"):
            if not self.manual:
                self.throttle = self.turn = 0
            self.manual = True
            if k == "w":
                self.throttle += STEP
            elif k == "s":
                self.throttle -= STEP
            elif k == "d":
                self.turn += STEP
            elif k == "a":
                self.turn -= STEP
            else:
                self.turn = 0
            self.throttle = max(-MAXV, min(MAXV, self.throttle))
            self.turn = max(-MAXV, min(MAXV, self.turn))
            self.send("M %d %d" % mix(self.throttle, self.turn, MAXV))
        elif k in (" ", "space"):
            self.throttle = self.turn = 0
            self.manual = False
            self.send("S")
        elif k == "b":
            self.send("SETHOME")
        elif k == "t":
            if self.target is None:
                print("no target: start with --target \"lat, lon\"")
                return
            if self.manual:
                self.send("S")
            self.throttle = self.turn = 0
            self.manual = False
            self.send("GOTO %.7f %.7f back" % self.target)
        elif k in ("1", "2", "3"):
            if self.manual:
                self.send("S")
            self.throttle = self.turn = 0
            self.manual = False
            self.send("SHAPE %s %g" % ({"1": "square", "2": "triangle", "3": "circle"}[k], self.size))
        elif k in ("g", "j", "l", "u", "h", "z", "k", "y"):
            if self.manual:
                self.send("S")
            self.throttle = self.turn = 0
            self.manual = False
            self.send({"g": "GO %d" % self.cruise, "j": "TURN %d" % -self.angle, "l": "TURN %d" % self.angle,
                       "u": "TURN 180", "h": "HOME", "z": "GYROCAL", "k": "SCALECAL", "y": "SPINTEST"}[k])

    # ------------------------------------------------------------- figure
    def build_figure(self):
        # the default matplotlib shortcuts (s=save, k/l=log scale, g=grid, h/r=home, q=quit ...) would fight our keys
        for name in [n for n in matplotlib.rcParams if n.startswith("keymap.")]:
            matplotlib.rcParams[name] = []
        self.fig = plt.figure(figsize=(13, 7.6))
        self.fig.canvas.manager.set_window_title("DDBoat - simulation")
        self.ax = self.fig.add_axes([0.05, 0.20, 0.59, 0.76])
        self.ax.set_facecolor("#dcebf7")
        self.ax.grid(True, color="#8fb4d3", alpha=0.45, lw=0.8)
        self.ax.tick_params(labelsize=8)
        (self.l_trail,) = self.ax.plot([], [], color="#2f7fc1", lw=2, zorder=3)
        self.sc_fix = self.ax.scatter([], [], s=14, color="#6b7785", alpha=0.6, zorder=2)
        (self.l_est,) = self.ax.plot([], [], color="#e07b00", lw=2, ls="--", zorder=4)
        (self.l_home,) = self.ax.plot([], [], color="#7a3fb5", lw=1.5, ls=":", zorder=3)
        (self.l_goal,) = self.ax.plot([], [], "*", color="#c0392b", ms=16, zorder=5)
        (self.l_path,) = self.ax.plot([], [], color="#0f9d58", lw=2.2, ls="--", marker="o", ms=4, alpha=0.8, zorder=2)
        self.ax.plot([0], [0], "+", color="#7a3fb5", ms=12, mew=2, zorder=3)
        self.c_home = Circle((0, 0), 4, fill=False, ec="#7a3fb5", ls="--", lw=1.5, zorder=3, visible=False)
        self.ax.add_patch(self.c_home)
        self.t_home = self.ax.text(0, 0, "дім", color="#7a3fb5", fontweight="bold", visible=False, zorder=5)
        self.boat = Polygon([[0, 0]] * 4, closed=True, fc="#1f4e79", ec="white", lw=0.8, zorder=6)
        self.ax.add_patch(self.boat)
        self.ax.set_title("справжнє положення (синій), курс за оцінкою човна (оранжевий пунктир), "
                          "точки GPS (сірі), «дім» (фіолетовий), фігура (зелений)", fontsize=9, color="#555")

        self.side = self.fig.add_axes([0.66, 0.17, 0.33, 0.79])
        self.side.axis("off")
        self.t_mode = self.side.text(0.0, 0.985, "", fontsize=18, fontweight="bold", va="top",
                                     transform=self.side.transAxes)
        self.t_stats = self.side.text(0.0, 0.90, "", fontsize=10.5, va="top", family="monospace",
                                      transform=self.side.transAxes, linespacing=1.55)
        self.side.text(0.0, 0.58, "W/S газ  A/D поворот  C кермо рівно  ПРОБІЛ стоп\n"
                                  "G прямо  J/L поворот на 90°  U розворот  H додому  B дім тут\n"
                                  "Z гіро-нуль  K шкала гіро  Y spin-тест\n"
                                  "1 квадрат  2 трикутник  3 коло (%.0f м, звідси)\n" % self.size +
                                  ("T пливти до цілі (червона зірка) і назад\n" if self.target else "") +
                                  "(спершу клікни по вікну)", fontsize=9, va="top", color="#444",
                       transform=self.side.transAxes, linespacing=1.5)
        self.t_log = self.side.text(0.0, 0.35, "", fontsize=8.8, va="top", family="monospace",
                                    transform=self.side.transAxes, linespacing=1.4)
        self.t_busy = self.fig.text(0.34, 0.55, "", fontsize=22, ha="center", color="#333",
                                    bbox=dict(fc="white", ec="none", alpha=0.8))

        # sliders ("the water") + buttons
        def sl(y, label, lo, hi, init, step):
            ax = self.fig.add_axes([0.16, y, 0.17, 0.022])
            s = Slider(ax, label, lo, hi, valinit=init, valstep=step)
            s.label.set_fontsize(8.5)
            s.valtext.set_fontsize(8.5)
            s.on_changed(self.env_changed)
            return s
        self.s_cur = sl(0.125, "течія, м/с", 0, 0.4, 0, 0.01)
        self.s_dir = sl(0.092, "напрям течії, °", 0, 359, 90, 1)
        self.s_gps = sl(0.059, "шум GPS, м", 0, 6, 1.2, 0.1)
        self.s_gain = sl(0.026, "гіро ×(реально)", 0.5, 1.5, 1.0, 0.01)
        ax = self.fig.add_axes([0.50, 0.125, 0.14, 0.022])
        self.s_dead = Slider(ax, "мертва зона мотора", 0, 80, valinit=0, valstep=1)
        self.s_dead.label.set_fontsize(8.5)
        self.s_dead.valtext.set_fontsize(8.5)
        self.s_dead.on_changed(self.env_changed)
        bax = self.fig.add_axes([0.37, 0.05, 0.13, 0.04])
        self.b_hand = Button(bax, "Крутнути руками 360°", color="#e9eef3")
        self.b_hand.label.set_fontsize(8.5)
        self.b_hand.on_clicked(lambda e: self.world and self.world.hand_turn())
        rax = self.fig.add_axes([0.51, 0.05, 0.13, 0.04])
        self.b_reset = Button(rax, "Перезапустити", color="#e9eef3")
        self.b_reset.label.set_fontsize(8.5)
        self.b_reset.on_clicked(self.reset)

        self.fig.canvas.mpl_connect("key_press_event", lambda ev: ev.key and self.press(ev.key))
        self.fig.canvas.mpl_connect("scroll_event", self.scroll)
        self.zoom = 1.0
        self.anim = FuncAnimation(self.fig, self.update, interval=100, cache_frame_data=False)

    def env_changed(self, _=None):
        if self.world is None or self.building:
            return
        sp, d = self.s_cur.val, math.radians(self.s_dir.val)
        self.world.set_env({"current_e": sp * math.sin(d), "current_n": sp * math.cos(d), "gps_noise": self.s_gps.val,
                            "gyro_gain": self.s_gain.val, "deadband": self.s_dead.val})

    def reset(self, _=None):
        self.throttle = self.turn = 0
        self.manual = False
        threading.Thread(target=self._build, daemon=True).start()

    def scroll(self, ev):
        self.zoom = max(0.3, min(5.0, self.zoom * (1.12 if ev.button == "up" else 0.89)))

    # ------------------------------------------------------------- one frame
    def fit(self, boat, home, st):
        pts = [(0, 0), (boat["e"], boat["n"])] + ([tuple(home)] if home else []) + self.trail[::5]
        pts += [tuple(p) for p in (st.get("path") or [])]
        if self.target is not None and self.world is not None:
            pts.append(tuple(self.world.sim.frame.to_xy(*self.target)))
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        w, h = max(max(xs) - min(xs), 24), max(max(ys) - min(ys), 24)
        bb = self.ax.get_window_extent()
        ratio = bb.width / max(bb.height, 1)
        half_h = max(h / 2 + 6, (w / 2 + 6) / ratio) / self.zoom
        k = 0.15
        self.view[0] += ((max(xs) + min(xs)) / 2 - self.view[0]) * k
        self.view[1] += ((max(ys) + min(ys)) / 2 - self.view[1]) * k
        self.view[2] += (half_h - self.view[2]) * k
        cx, cy, hh = self.view
        self.ax.set_xlim(cx - hh * ratio, cx + hh * ratio)
        self.ax.set_ylim(cy - hh, cy + hh)

    def update(self, _frame=None):
        if self.world is None or self.building:
            self.t_busy.set_text("Калібрую гіроскоп…")
            return []
        self.t_busy.set_text("")
        # heartbeat, like the real client (keeps the 1 s watchdog happy)
        self.send("M %d %d" % mix(self.throttle, self.turn, MAXV) if self.manual else "P")
        try:
            st = self.world.state()
        except Exception:
            return []
        if st["epoch"] != self.epoch:
            self.epoch, self.trail, self.log = st["epoch"], [], []
        b, e = st["boat"], st["est"]
        self.trail.append((b["e"], b["n"]))
        del self.trail[:-6000]
        self.l_trail.set_data([p[0] for p in self.trail], [p[1] for p in self.trail])
        if st["fixes"]:
            self.sc_fix.set_offsets(st["fixes"])
        # boat hull, rotated by the TRUE heading (compass: 0 = north, clockwise)
        a = math.radians(b["hd"])
        sc = self.view[2] / 25.0 * 1.4
        pts = [(0, 2.2), (1.2, -1.6), (0, -0.8), (-1.2, -1.6)]
        self.boat.set_xy([(b["e"] + (x * math.cos(a) + y * math.sin(a)) * sc,
                           b["n"] + (-x * math.sin(a) + y * math.cos(a)) * sc) for x, y in pts])
        if e["hdg"] is not None:
            ea = math.radians(e["hdg"])
            self.l_est.set_data([b["e"], b["e"] + math.sin(ea) * self.view[2] * 0.35],
                                [b["n"], b["n"] + math.cos(ea) * self.view[2] * 0.35])
        if e["home"]:
            h = e["home"]
            self.c_home.set_center(h)
            self.c_home.set_radius(st["cfg"]["arrive_radius"])
            self.c_home.set_visible(True)
            self.t_home.set_position((h[0] + 1.0, h[1] + 1.0))
            self.t_home.set_visible(True)
            self.l_home.set_data([b["e"], h[0]] if st["mode"] == "HOME" else [], [b["n"], h[1]] if st["mode"] == "HOME" else [])
        goal = st.get("goal")
        if goal is None and self.target is not None and self.world is not None:
            goal = list(self.world.sim.frame.to_xy(*self.target))     # show it before T is pressed
        if goal:
            self.l_goal.set_data([goal[0]], [goal[1]])
        if st.get("path"):
            self.l_path.set_data([p[0] for p in st["path"]], [p[1] for p in st["path"]])
        else:
            self.l_path.set_data([], [])
        self.fit(b, e["home"], st)
        self.t_mode.set_text(st["mode"])
        self.t_mode.set_color(MODE_COLOR.get(st["mode"], "#333"))
        self.t_stats.set_text(
            "курс справжній  %5.0f°\n"
            "курс оцінка     %5s\n"
            "швидкість       %5.2f м/с\n"
            "до дому         %5s\n"
            "GPS вік         %5s\n"
            "шкала гіро      %5.2f%s\n"
            "мотори    L=%4d  R=%4d%s" % (
                b["hd"], "?" if e["hdg"] is None else "%.0f°" % e["hdg"], b["v"],
                "-" if e["dist"] is None else "%.1f м" % e["dist"],
                "-" if e["gps_age"] is None else "%.1f с" % e["gps_age"],
                e["scale"], "" if e["cal"] else "  (не калібр.)", st["cmd"][0], st["cmd"][1],
                ("\nкрутимо руками… %.0f с" % st["hand"]) if st["hand"] > 0 else "") +
            (("\nфігура: сторона %d/%d, від лінії %.1f м" % (st["leg"] + 1, len(st["path"]) - 1, st["xte"]))
             if st["mode"] == "SHAPE" and st.get("path") else "") +
            (("\nдо цілі %.1f м (по прямій)" % math.hypot(goal[0] - b["e"], goal[1] - b["n"])) if goal else ""))
        self.log = [m["text"] for m in st["msgs"]][-9:]
        self.t_log.set_text("повідомлення човна:\n" + "\n".join(("• " + t)[:62] for t in self.log))
        return []


def main():
    ap = argparse.ArgumentParser(description="Simulated DDBoat in a matplotlib window (fully local)")
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VALUE",
                    help="navigation parameter, e.g. --set kp_heading=0.8 (can be repeated)")
    ap.add_argument("--size", type=float, default=20.0, help="meters, size of the shapes (keys 1 2 3)")
    ap.add_argument("--start", help='"lat, lon" where the simulated boat starts (from Google Maps)')
    ap.add_argument("--target", help='"lat, lon" for key T (from Google Maps)')
    args = ap.parse_args()
    import nav
    start = nav.parse_latlon(args.start) if args.start else None
    target = nav.parse_latlon(args.target) if args.target else None
    if target and not start:
        print("--target needs --start too (the simulated boat must float near the target)")
        return
    app = App(args.set, args.size, start, target)
    app.build_figure()
    print("Window opened. Click on it once, then use W/S/A/D, G, J, L, U, H, B, Z, K, Y, 1, 2, 3, T, SPACE.")
    plt.show()
    app.worker_run = False
    if app.world is not None:
        app.world._pump_run = False
        app.world.boat.stop()
        app.world.runner.stop()


if __name__ == "__main__":
    main()
