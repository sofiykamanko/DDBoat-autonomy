"""Simulated crossing between two GPS points (e.g. taken from Google Maps) -- runs on the laptop.

    python3 mission.py --start "48.19912, -3.01478" --target "48.20105, -3.01197"
                       [--wind 0.15 --wind-dir 90] [--gps-noise 2] [--heading 200] [--stay]

How to get the points: in Google Maps, right-click on the water on our side -> the first line of
the menu is "lat, lon" (click it to copy). Same on the other side. Check on the map that the straight
line between them is over water: the simulation has no shore.

What happens (the SAME code as on the boat, nav.Navigator, only the boat/GPS/gyro are simulated):
  1. the boat floats at point A, its first GPS fixes become the local frame origin m and "home"
  2. target B (lat, lon) -> local x/y in meters with the course formulas
        x = rho0 * cos(ly) * sin(lx - lx_m),  y = rho0 * sin(ly - ly_m)
  3. every 0.1 s: distance + bearing to B from the GPS position, heading error against the
     estimated heading (gyro + GPS course), spin on the spot if the error > 60 deg, else drive
     and steer; arrived when the mean of the last 3 GPS fixes is inside arrive_radius
  4. then the same logic back to home A (unless --stay)
Prints every step and saves a PNG (track, A, B, distance and heading over time).
"""
from __future__ import print_function
import argparse
import math
import os
import random
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import nav
import nav_sim

DEMO_A = "48.19950, -3.01560"
DEMO_B = "48.20070, -3.01390"


def simulate(a_ll, b_ll, wind=0.0, wind_dir=90.0, gps_noise=2.0, heading=None, stay=False,
             seed=1, sets=(), max_time=1800.0):
    rng = random.Random(seed)
    if heading is None:
        heading = rng.uniform(0, 360)
    cur = (wind * math.sin(math.radians(wind_dir)), wind * math.cos(math.radians(wind_dir)))
    boat = nav_sim.SimBoat(lat0=a_ll[0], lon0=a_ll[1], heading=heading, current=cur, gps_noise_m=gps_noise,
                           seed=seed)
    cfg = nav.NavConfig()
    for item in sets:
        k, _, v = item.partition("=")
        setattr(cfg, k.strip(), type(getattr(cfg, k.strip()))(v.strip()))
    nv = nav.Navigator(cfg)
    dt, t = 0.02, 0.0
    # gyro calibration, boat still
    s = []
    for _ in range(100):
        boat.step(dt)
        s.append(boat.gyro_z_dps())
        t += dt
    nv.est.set_bias(sum(s) / len(s))
    rec = {"t": [], "true": [], "fix": [], "mode": [], "hdg": [], "true_hdg": [], "dist_b": [], "events": []}
    next_ctl = [0.0]

    def run(seconds, until=None):
        nonlocal t
        end = t + seconds
        while t < end:
            boat.step(dt)
            nv.on_gyro(boat.gyro_z_dps(), dt)
            fix = boat.read_gps()
            if fix:
                nv.on_gps(fix[0], fix[1], fix[2], fix[3], t)
                rec["fix"].append(boat.frame.to_xy(fix[0], fix[1]))
            if t >= next_ctl[0]:
                l, r = nv.step(t)
                boat.send_arduino_cmd_motor(l, r)
                next_ctl[0] += 0.1
                for e in nv.pop_events():
                    rec["events"].append((t, e))
                rec["t"].append(t)
                rec["true"].append((boat.e, boat.n))
                rec["mode"].append(nv.mode)
                rec["hdg"].append(nv.est.heading())
                rec["true_hdg"].append(boat.heading)
                rec["dist_b"].append(math.hypot(b_xy[0] - boat.e, b_xy[1] - boat.n))
            t += dt
            if until and until():
                break

    b_xy = boat.frame.to_xy(*b_ll)          # true position of B in the simulator frame (origin = A)
    run(6.0)                                # sitting at A: first fixes -> frame origin m and home
    ok, msg = nv.command_goto(b_ll[0], b_ll[1], t, back=not stay)
    rec["events"].append((t, ("GOTO accepted: " if ok else "GOTO refused: ") + msg))
    if ok:
        run(max_time, until=lambda: nv.mode == "IDLE")
    return boat, nv, rec, ok


def main():
    ap = argparse.ArgumentParser(description="Simulate a crossing between two GPS points")
    ap.add_argument("--start", help='point A "lat, lon" (our side), from Google Maps')
    ap.add_argument("--target", help='point B "lat, lon" (other side), from Google Maps')
    ap.add_argument("--wind", type=float, default=0.0, help="drift speed from wind / current, m/s (try 0.1-0.3)")
    ap.add_argument("--wind-dir", type=float, default=90.0, help="direction the drift pushes TO, deg (90 = east)")
    ap.add_argument("--gps-noise", type=float, default=2.0, help="GPS error, m (real: 2-5)")
    ap.add_argument("--heading", type=float, default=None, help="where the bow points at the start, deg (random)")
    ap.add_argument("--stay", action="store_true", help="stop at B instead of coming back")
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VALUE", help="navigation parameter")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--no-show", action="store_true", help="only save the PNG")
    args = ap.parse_args()

    if not args.start or not args.target:
        print("DEMO points (give yours with --start \"lat, lon\" --target \"lat, lon\" from Google Maps)")
    a_ll = nav.parse_latlon(args.start or DEMO_A)
    b_ll = nav.parse_latlon(args.target or DEMO_B)

    f = nav.LocalFrame(*a_ll)
    bx, by = f.to_xy(*b_ll)
    dist = math.hypot(bx, by)
    brg = math.degrees(math.atan2(bx, by)) % 360.0
    print("\n1) points")
    print("   A (start)  lat %.6f  lon %.6f" % a_ll)
    print("   B (target) lat %.6f  lon %.6f" % b_ll)
    print("2) B in the local frame of A (course formulas, rho0 = %.0f m):" % nav.EARTH_R)
    print("   x = rho0*cos(%.5f deg)*sin(%.6f deg) = %.1f m (east)" % (b_ll[0], b_ll[1] - a_ll[1], bx))
    print("   y = rho0*sin(%.6f deg)               = %.1f m (north)" % (b_ll[0] - a_ll[0], by))
    print("3) distance %.1f m, bearing %.0f deg (0 = north, clockwise)" % (dist, brg))
    if dist > 2000:
        print("   more than 2 km: check the coordinates (maybe lat and lon are swapped)")
        sys.exit(1)

    boat, nv, rec, ok = simulate(a_ll, b_ll, args.wind, args.wind_dir, args.gps_noise, args.heading,
                                 args.stay, args.seed, args.set)
    print("4) simulation (wind %.2f m/s to %.0f deg, GPS noise %.1f m, start heading %.0f deg)"
          % (args.wind, args.wind_dir, args.gps_noise, rec["true_hdg"][0] if rec["true_hdg"] else 0))
    t_arrive = None
    for te, e in rec["events"]:
        print("   %6.1f s  %s" % (te, e))
        if "arrived at the target" in e and t_arrive is None:
            t_arrive = te
    if not ok:
        sys.exit(1)
    t0 = next((te for te, e in rec["events"] if e.startswith("GOTO accepted")), 0.0)
    path = sum(math.hypot(rec["true"][i][0] - rec["true"][i - 1][0], rec["true"][i][1] - rec["true"][i - 1][1])
               for i in range(1, len(rec["true"])))
    print("5) result")
    if t_arrive is not None:
        i = min(range(len(rec["t"])), key=lambda k: abs(rec["t"][k] - t_arrive))
        print("   reached B in %.0f s (%.1f min), true distance to B there: %.1f m"
              % (t_arrive - t0, (t_arrive - t0) / 60.0, rec["dist_b"][i]))
    else:
        print("   did NOT reach B")
    if not args.stay:
        e, n = rec["true"][-1]
        print("   back at A after %.0f s, true distance to A: %.1f m" % (rec["t"][-1] - t0, math.hypot(e, n)))
    print("   distance sailed %.0f m (straight line there%s: %.0f m)"
          % (path, " and back" if not args.stay else "", dist * (1 if args.stay else 2)))

    if args.no_show:
        import matplotlib
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig = plt.figure(figsize=(14, 7))
    fig.canvas.manager.set_window_title("DDBoat - simulated crossing")
    ax = fig.add_axes([0.05, 0.08, 0.5, 0.84])
    ax.set_aspect("equal", adjustable="datalim")
    ax.grid(True, alpha=0.4)
    ax.set_facecolor("#dcebf7")
    ax.plot([0, bx], [0, by], ":", color="#555", lw=1, label="straight line A-B")
    ax.scatter([p[0] for p in rec["fix"]], [p[1] for p in rec["fix"]], s=5, color="#6b7785", alpha=0.4,
               label="GPS fixes")
    colors = {"GOTO": "#0f7d7d", "HOME": "#7a3fb5", "IDLE": "#9aa5b1"}
    for mode, c in colors.items():
        xs = [p[0] if m == mode else float("nan") for p, m in zip(rec["true"], rec["mode"])]
        ys = [p[1] if m == mode else float("nan") for p, m in zip(rec["true"], rec["mode"])]
        if any(m == mode for m in rec["mode"]):
            ax.plot(xs, ys, "-", color=c, lw=2.2, label={"GOTO": "to B", "HOME": "back to A",
                                                         "IDLE": "stopped"}[mode])
    r = nv.cfg.arrive_radius
    for (x, y), name in (((0.0, 0.0), "A"), ((bx, by), "B")):
        ax.add_patch(plt.Circle((x, y), r, fill=False, ls="--", color="#c0392b"))
        ax.plot(x, y, "*", color="#c0392b", ms=14)
        ax.text(x + r, y + r, name, fontsize=14, fontweight="bold", color="#c0392b")
    if args.wind > 0:
        ax.annotate("", xy=(0.12 * dist * math.sin(math.radians(args.wind_dir)),
                            0.12 * dist * math.cos(math.radians(args.wind_dir))), xytext=(0, 0),
                    arrowprops=dict(arrowstyle="->", color="#2f7fc1", lw=2))
        ax.plot([], [], "-", color="#2f7fc1", label="wind / drift %.2f m/s" % args.wind)
    ax.set_xlabel("x = east of A, m")
    ax.set_ylabel("y = north of A, m")
    ax.legend(fontsize=8, loc="best")
    ax.set_title("A %.6f, %.6f  ->  B %.6f, %.6f   (%.0f m, bearing %.0f deg)"
                 % (a_ll[0], a_ll[1], b_ll[0], b_ll[1], dist, brg), fontsize=9)

    tt = [x - t0 for x in rec["t"]]
    ax2 = fig.add_axes([0.62, 0.56, 0.35, 0.36])
    ax2.plot(tt, rec["dist_b"], color="#0f7d7d")
    ax2.set_ylabel("distance to B, m")
    ax2.grid(True, alpha=0.4)
    ax3 = fig.add_axes([0.62, 0.08, 0.35, 0.38], sharex=ax2)
    ax3.plot(tt, rec["true_hdg"], ".", ms=1.5, color="#1f4e79", label="true heading")
    ax3.plot(tt, [h if h is not None else float("nan") for h in rec["hdg"]], ".", ms=1.5, color="#e07b00",
             label="boat's estimate")
    ax3.axhline(brg, color="#0f7d7d", ls="--", lw=1, label="bearing A->B")
    ax3.axhline((brg + 180) % 360, color="#7a3fb5", ls="--", lw=1, label="bearing B->A")
    ax3.set_ylim(0, 360)
    ax3.set_ylabel("heading, deg")
    ax3.set_xlabel("time since the order, s")
    ax3.grid(True, alpha=0.4)
    ax3.legend(fontsize=7, loc="upper right")
    out_dir = os.path.join(HERE, "sim_results")
    if not os.path.isdir(out_dir):
        os.makedirs(out_dir)
    png = os.path.join(out_dir, "mission_%.5f_%.5f_to_%.5f_%.5f.png" % (a_ll + b_ll))
    fig.savefig(png, dpi=110)
    print("saved %s" % png)
    if not args.no_show:
        plt.show()


if __name__ == "__main__":
    main()
