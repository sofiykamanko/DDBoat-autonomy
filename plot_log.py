"""Draw a boat run from its telemetry CSV -- run this ON THE LAPTOP after ./boat.sh fetch.

    python3 plot_log.py                 # newest log in boat_logs/logs (or logs/)
    python3 plot_log.py path/to/nav_XXXX.csv [--no-show]

Left: the track on the water (GPS, colored by mode), home, and every planned shape (dashed green).
Right: heading and motor commands over time. A PNG is saved next to the CSV, and a short summary
(how far the boat was from each planned shape, where it ended) is printed.
"""
from __future__ import print_function
import argparse
import glob
import math
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import nav

MODE_COLOR = {"IDLE": "#9aa5b1", "MANUAL": "#1c5a96", "GO": "#1d6b43", "TURN": "#c08a00",
              "HOME": "#7a3fb5", "SPINTEST": "#8f2457", "SHAPE": "#0f9d58", "GOTO": "#c0392b"}
TARGET_RE = re.compile(r"target E(-?[\d.]+) N(-?[\d.]+) \((-?[\d.]+) (-?[\d.]+)\)")
PATH_RE = re.compile(r"(square|triangle|circle) ([\d.]+) m path ready: start E(-?[\d.]+) N(-?[\d.]+) "
                     r"first side heading (\d+)")


def fnum(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def load(path):
    rows = []
    with open(path) as f:
        header = f.readline().strip().split(",")
        for line in f:
            cells = line.rstrip("\n").split(",")
            if len(cells) < len(header):
                cells += [""] * (len(header) - len(cells))
            rows.append(dict(zip(header, cells[:len(header) - 1] + [",".join(cells[len(header) - 1:])])))
    return rows


def seg_dist(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    l2 = dx * dx + dy * dy
    t = 0.0 if l2 == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def smooth(v, k=2):
    """Centered moving average over 2k+1 points (GPS noise is a few meters)."""
    out = []
    for i in range(len(v)):
        w = v[max(0, i - k):i + k + 1]
        out.append(sum(w) / len(w))
    return out


def newest_log():
    files = []
    for d in ("boat_logs/logs", "logs"):
        files += glob.glob(os.path.join(HERE, d, "nav_*.csv"))
    return max(files, key=lambda p: (os.path.basename(p), os.path.getmtime(p))) if files else None


def analyse(rows):
    """Extract GPS fixes, shapes (with the fixes recorded while drawing them) and the events."""
    fixes, shapes, events = [], [], []
    targets = []
    last = None
    current = None
    for r in rows:
        t = fnum(r.get("t"))
        e, n = fnum(r.get("east")), fnum(r.get("north"))
        ev = r.get("event", "").strip()
        if ev:
            for one in ev.split(";"):
                events.append((t, one))
                mt = TARGET_RE.search(one)
                if mt:
                    targets.append((float(mt.group(1)), float(mt.group(2)), mt.group(3), mt.group(4)))
                m = PATH_RE.search(one)
                if m:
                    kind, size = m.group(1), float(m.group(2))
                    origin = (float(m.group(3)), float(m.group(4)))
                    pts = nav.shape_to_world(nav.shape_points(kind, size), origin, float(m.group(5)))
                    current = {"kind": kind, "size": size, "path": pts, "fixes": [], "t0": t, "end": None}
                    shapes.append(current)
        if e is not None and n is not None and (e, n) != last:
            fixes.append((t, e, n, r.get("mode", "")))
            last = (e, n)
            if current is not None and r.get("mode") == "SHAPE":
                current["fixes"].append((e, n))
        if current is not None and r.get("mode") != "SHAPE" and current["fixes"] and current["end"] is None:
            current["end"] = current["fixes"][-1]
            current = None
    for s in shapes:
        d = [min(seg_dist(p, s["path"][i], s["path"][i + 1]) for i in range(len(s["path"]) - 1)) for p in s["fixes"]]
        s["mean"] = sum(d) / len(d) if d else None
        s["max"] = max(d) if d else None
        end = s["end"] or (s["fixes"][-1] if s["fixes"] else None)
        s["end_dist"] = None if end is None else math.hypot(end[0] - s["path"][0][0], end[1] - s["path"][0][1])
    analyse.targets = targets
    return fixes, shapes, events


def main():
    ap = argparse.ArgumentParser(description="Plot a DDBoat telemetry CSV")
    ap.add_argument("csv", nargs="?", help="log file (default: newest in boat_logs/logs)")
    ap.add_argument("--no-show", action="store_true", help="only save the PNG")
    args = ap.parse_args()
    path = args.csv or newest_log()
    if not path or not os.path.exists(path):
        print("No log found. Get them from the boat first:  ./boat.sh fetch")
        sys.exit(1)
    if args.no_show:
        import matplotlib
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    rows = load(path)
    if not rows:
        print("%s is empty" % path)
        sys.exit(1)
    fixes, shapes, events = analyse(rows)
    t = [fnum(r["t"]) for r in rows]
    print("%s: %.0f s, %d rows, %d GPS positions, %d shapes" % (os.path.basename(path), t[-1] or 0, len(rows),
                                                                len(fixes), len(shapes)))
    for i, s in enumerate(shapes, 1):
        if s["mean"] is None:
            print("  shape %d: %s %.0f m, no GPS while drawing" % (i, s["kind"], s["size"]))
            continue
        print("  shape %d: %s %.0f m  GPS points off the line: mean %.1f m, max %.1f m  ends %.1f m from its start"
              % (i, s["kind"], s["size"], s["mean"], s["max"], s["end_dist"]))
    for te, text in events:
        print("  %7.1f s  %s" % (te or 0, text))

    fig = plt.figure(figsize=(14, 7))
    fig.canvas.manager.set_window_title(os.path.basename(path))
    ax = fig.add_axes([0.05, 0.08, 0.5, 0.86])
    ax.set_aspect("equal", adjustable="datalim")
    ax.grid(True, alpha=0.4)
    ax.set_xlabel("east, m")
    ax.set_ylabel("north, m")
    for s in shapes:
        ax.plot([p[0] for p in s["path"]], [p[1] for p in s["path"]], "--o", color="#0f9d58", ms=3, lw=1.8,
                alpha=0.7, label="planned %s %.0f m" % (s["kind"], s["size"]))
    # raw GPS positions as dots (they jump by a few meters), and a smoothed line per mode run
    ax.scatter([f[1] for f in fixes], [f[2] for f in fixes], s=6, alpha=0.35,
               c=[MODE_COLOR.get(f[3], "#333") for f in fixes], zorder=2)
    groups = []                                   # consecutive fixes with the same mode
    for f in fixes:
        if groups and groups[-1][-1][3] == f[3]:
            groups[-1].append(f)
        else:
            groups.append(([groups[-1][-1]] if groups else []) + [f])   # joined to the previous run
    for g in groups:
        mode = g[-1][3]
        if mode != "IDLE" and len(g) > 1:
            ax.plot(smooth([p[1] for p in g]), smooth([p[2] for p in g]), "-",
                    color=MODE_COLOR.get(mode, "#333"), lw=2.2, zorder=3)
    if fixes:
        ax.plot(fixes[0][1], fixes[0][2], "^", color="black", ms=10, label="first fix")
        ax.plot(fixes[-1][1], fixes[-1][2], "s", color="black", ms=8, label="last fix")
    for te, tn, la, lo in getattr(analyse, "targets", []):
        ax.plot(te, tn, "*", color="#c0392b", ms=16, zorder=5)
        ax.text(te + 2, tn + 2, "target %s, %s" % (la, lo), fontsize=8, color="#c0392b")
    homes = [(fnum(r["home_e"]), fnum(r["home_n"])) for r in rows if fnum(r.get("home_e")) is not None]
    if homes:
        ax.plot(homes[-1][0], homes[-1][1], "P", color=MODE_COLOR["HOME"], ms=12, label="home")
    for m, c in MODE_COLOR.items():
        if any(f[3] == m for f in fixes):
            ax.plot([], [], "-", color=c, lw=3, label=m)
    ax.legend(fontsize=8, loc="best")
    ax.set_title("track: GPS points (dots) and smoothed line, colored by mode", fontsize=10)

    ax2 = fig.add_axes([0.62, 0.69, 0.35, 0.26])
    ax2.plot(t, [fnum(r["heading"]) for r in rows], ".", ms=2, color="#e07b00", label="heading (estimate)")
    ax2.set_ylabel("heading, deg")
    ax2.set_ylim(0, 360)
    ax2.grid(True, alpha=0.4)
    ax2.legend(fontsize=8, loc="upper right")
    ax4 = fig.add_axes([0.62, 0.385, 0.35, 0.25], sharex=ax2)
    ax4.plot(t, [fnum(r.get("xte")) for r in rows], "-", lw=1, color="#0f9d58")
    ax4.axhline(0, color="#333", lw=0.8)
    ax4.set_ylabel("off the line, m\n(+ = right of it)", fontsize=8)
    ax4.grid(True, alpha=0.4)
    ax3 = fig.add_axes([0.62, 0.08, 0.35, 0.25], sharex=ax2)
    ax3.plot(t, [fnum(r["left"]) for r in rows], "-", lw=1, color="#1c5a96", label="left motor")
    ax3.plot(t, [fnum(r["right"]) for r in rows], "-", lw=1, color="#c0392b", label="right motor")
    ax3.set_xlabel("time, s")
    ax3.set_ylabel("command")
    ax3.grid(True, alpha=0.4)
    ax3.legend(fontsize=8, loc="upper right")
    # mode bands on both time plots
    start = 0
    for i in range(1, len(rows) + 1):
        if i == len(rows) or rows[i]["mode"] != rows[start]["mode"]:
            m = rows[start]["mode"]
            if m != "IDLE" and t[start] is not None and t[i - 1] is not None:
                for a in (ax2, ax3, ax4):
                    a.axvspan(t[start], t[i - 1], color=MODE_COLOR.get(m, "#ccc"), alpha=0.12, lw=0)
            start = i

    png = os.path.splitext(path)[0] + ".png"
    fig.savefig(png, dpi=110)
    print("saved %s" % png)
    if not args.no_show:
        plt.show()


if __name__ == "__main__":
    main()
