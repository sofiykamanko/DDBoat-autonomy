"""DDBoat remote control -- run this ON YOUR LAPTOP.

Connects to server.py on the boat. Drive it by hand with WASD, or give it simple
autonomous orders (hold course, turn by an angle, come back to the start point).

Manual (terminals don't report key releases, so throttle and turn are "sticky":
each press changes them by a step and they stay until changed again):
    W / S     increase / decrease forward throttle
    A / D     turn left / right (more presses = sharper turn)
    C         center the steering (turn = 0)
    SPACE     stop everything (also cancels any autonomous order)
    Q         quit (motors are stopped, except while the boat is going HOME)

Autonomous (any manual key takes the control back):
    G         go straight, holding the current heading
    J / L     turn left / right in place by --angle degrees (default 90), then stop
    U         U-turn (180 degrees to the right), then stop
    H         come back to the home point (where the boat started)
    B         set the home point here ("base")
    --map     also opens a live map window: boat, trail, home, planned shape (keys work there too)
    T         go to the --target GPS point (copied from Google Maps), then come back home
              (--stay: stop at the target). Keeps going if the Wi-Fi link is lost.
    1 / 2 / 3 draw a square / triangle / circle (--size meters) starting HERE: the first side goes
              where the bow points, the boat turns right and ends where it started.
              Wind / current drift is corrected. Tip: drive with G for a few seconds first.
    Z         re-calibrate the gyro (boat must be still for 2 s)

Self-calibration (details in FIELD_GUIDE.md, no internet needed):
    K         gyro scale: press K, turn the boat BY HAND one full turn clockwise, press K again
    Y         spin test: the boat spins on the spot with growing power and learns spin_min / spin_max

Usage:
    python3 client.py <boat-ip> [--port 5000] [--step 25] [--max 200] [--cruise 80] [--angle 90] [--size 20]
                      [--set KEY=VALUE ...]     e.g. --set kp_heading=0.8 --set spin_min=60
"""
from __future__ import print_function
import sys
import time
import socket
import select
import termios
import tty
import argparse
import os
import subprocess

SEND_PERIOD = 0.1  # seconds; also serves as heartbeat for the server watchdog


def mix(throttle, turn, max_speed):
    """Differential drive: turn > 0 means turn right (left prop faster)."""
    left = throttle + turn
    right = throttle - turn
    # scale down both sides if one saturates, so the turn ratio is preserved
    biggest = max(abs(left), abs(right), max_speed)
    left = int(left * max_speed / biggest)
    right = int(right * max_speed / biggest)
    return left, right


def parse_status(line):
    d = {}
    for tok in line.split()[1:]:
        if "=" in tok:
            k, v = tok.split("=", 1)
            d[k] = v
    return d


def format_status(st, manual, left, right):
    if not st:
        return "waiting for the boat ..."
    s = "%-6s" % st.get("mode", "?")
    s += " heading=%s" % st.get("hdg", "-")
    s += " home: %sm @%s" % (st.get("dist", "-"), st.get("brg", "-"))
    s += " gps=%ss speed=%sm/s" % (st.get("gps", "-"), st.get("spd", "-"))
    if st.get("mode") == "GOTO":
        s += " | target %sm away" % st.get("tgt", "-")
    if st.get("mode") == "SHAPE":
        s += " | %s side %s off-line %sm" % (st.get("shp", "?"), st.get("side", "?"), st.get("xte", "-"))
    if st.get("cal") == "0":
        s += " [gyro NOT calibrated: Z]"
    if manual:
        s += "  | L=%4d R=%4d" % (left, right)
    return s


def main():
    parser = argparse.ArgumentParser(description="DDBoat remote control client")
    parser.add_argument("host", help="IP address of the DDBoat")
    parser.add_argument("--port", type=int, default=5000)
    parser.add_argument("--step", type=int, default=25, help="change per key press")
    parser.add_argument("--max", type=int, default=200, help="max motor speed (<=255)")
    parser.add_argument("--cruise", type=int, default=80, help="throttle used by G (go straight)")
    parser.add_argument("--angle", type=int, default=90, help="angle used by J / L")
    parser.add_argument("--size", type=float, default=20.0,
                        help="meters: side of the square / triangle, diameter of the circle (keys 1 2 3)")
    parser.add_argument("--target", default=None, metavar='"LAT, LON"',
                        help='GPS point for key T, as copied from Google Maps, e.g. --target "48.19912, -3.01478"')
    parser.add_argument("--stay", action="store_true", help="T stops at the target instead of coming back")
    parser.add_argument("--map", action="store_true",
                        help="also open a live map window (keys work in it too)")
    parser.add_argument("--set", action="append", default=[], metavar="KEY=VALUE",
                        help="change a navigation parameter on the boat at connect time (can be repeated)")
    args = parser.parse_args()
    args.host = args.host.split("@")[-1]  # accept ssh-style user@host too
    target = None
    if args.target:
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        import nav
        try:
            target = nav.parse_latlon(args.target)
        except ValueError as e:
            print(e)
            sys.exit(1)

    sock = socket.create_connection((args.host, args.port), timeout=5)
    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

    throttle = 0
    turn = 0
    manual = False        # True once a manual key was pressed: only then we send M commands
    status = {}
    rxbuf = b""
    fd = sys.stdin.fileno()
    old_attrs = termios.tcgetattr(fd)
    print("Connected to %s:%d" % (args.host, args.port))
    print("W/S throttle, A/D turn, C center, SPACE stop, Q quit")
    print("G straight, J/L turn %d deg, U u-turn, H home, B set home, Z gyro calib" % args.angle)
    print("K gyro scale (turn the boat by hand), Y spin test")
    print("1 square, 2 triangle, 3 circle (%.0f m, starting here)" % args.size)
    if target:
        print("T = go to %.6f, %.6f%s" % (target[0], target[1], " and stay" if args.stay else " and come back"))
    print("\r")

    livemap = None
    if args.map:
        try:
            livemap = subprocess.Popen([sys.executable, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                                                     "livemap.py")],
                                       stdin=subprocess.PIPE, stdout=subprocess.PIPE, universal_newlines=True,
                                       bufsize=1)
            print("Live map window opening (keys work there too; click back here to type here)")
        except OSError as e:
            print("Could not open the live map (%s), going on without it" % e)

    def send(text):
        sock.sendall((text + "\n").encode("ascii"))

    def to_map(line):
        if livemap is not None:
            try:
                livemap.stdin.write(line + "\n")
                livemap.stdin.flush()
            except (IOError, OSError, ValueError):
                pass

    def say(text):
        sys.stdout.write("\r\033[K[boat] %s\r\n" % text)
        sys.stdout.flush()

    try:
        send("V 2")
        for item in args.set:
            key, _, value = item.partition("=")
            send("SET %s %s" % (key.strip(), value.strip()))
        tty.setcbreak(fd)
        last_send = 0.0
        while True:
            inputs = [sys.stdin, sock] + ([livemap.stdout] if livemap is not None else [])
            ready, _, _ = select.select(inputs, [], [], SEND_PERIOD)
            changed = False

            if sock in ready:
                data = sock.recv(4096)
                if not data:
                    print("\nBoat closed the connection")
                    break
                rxbuf += data
                while b"\n" in rxbuf:
                    line, rxbuf = rxbuf.split(b"\n", 1)
                    line = line.decode("ascii", "ignore").strip()
                    to_map(line)
                    if line.startswith("ST "):
                        status = parse_status(line)
                    elif line.startswith("MSG "):
                        say(line[4:])
                changed = True

            keys = []
            if sys.stdin in ready:
                keys.append(sys.stdin.read(1).lower())
            if livemap is not None and livemap.stdout in ready:
                data = os.read(livemap.stdout.fileno(), 1024).decode("ascii", "ignore")
                if not data:
                    livemap = None                # map window closed: keep driving from the terminal
                else:
                    for k in data.lower().split():
                        keys.append(" " if k == "space" else k[:1])
            quit_now = False
            for key in keys:
                if key in ("w", "s", "a", "d", "c"):
                    if not manual:
                        throttle = turn = 0   # always start manual control from zero
                    manual = True
                    if key == "w":
                        throttle += args.step
                    elif key == "s":
                        throttle -= args.step
                    elif key == "d":
                        turn += args.step
                    elif key == "a":
                        turn -= args.step
                    elif key == "c":
                        turn = 0
                elif key == " ":
                    throttle = turn = 0
                    manual = False
                    send("S")
                elif key == "b":
                    send("SETHOME")           # does not change how the boat is driven
                elif key == "t" and target is None:
                    say("no target: start the client with --target \"LAT, LON\" (from Google Maps)")
                elif key in ("g", "j", "l", "u", "h", "z", "k", "y", "1", "2", "3", "t"):
                    if manual:
                        send("S")             # leave manual mode cleanly: the last M command
                                              # must never keep running if the order is refused
                    throttle = turn = 0
                    manual = False
                    if key == "g":
                        send("GO %d" % args.cruise)
                    elif key == "j":
                        send("TURN %d" % -args.angle)
                    elif key == "l":
                        send("TURN %d" % args.angle)
                    elif key == "u":
                        send("TURN 180")
                    elif key == "h":
                        send("HOME")
                    elif key == "z":
                        send("GYROCAL")
                    elif key == "k":
                        send("SCALECAL")
                    elif key == "y":
                        send("SPINTEST")
                    elif key == "t":
                        send("GOTO %.7f %.7f %s" % (target[0], target[1], "stay" if args.stay else "back"))
                    else:
                        send("SHAPE %s %g" % ({"1": "square", "2": "triangle", "3": "circle"}[key], args.size))
                elif key == "q":
                    quit_now = True
                throttle = max(-args.max, min(args.max, throttle))
                turn = max(-args.max, min(args.max, turn))
                changed = True
            if quit_now:
                break

            now = time.time()
            if changed or now - last_send >= SEND_PERIOD:
                left, right = mix(throttle, turn, args.max)
                if manual:
                    send("M %d %d" % (left, right))
                else:
                    send("P")             # heartbeat only: keeps the watchdog alive
                last_send = now
                sys.stdout.write("\r\033[K" + format_status(status, manual, left, right))
                sys.stdout.flush()
    except socket.error:  # connection reset / broken pipe
        print("\nConnection lost")
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_attrs)
        try:
            if status.get("mode") in ("HOME", "GOTO"):
                print("\nDisconnected. The boat keeps going (%s): reconnect to watch, SPACE stops it."
                      % status.get("mode"))
            else:
                sock.sendall(b"S\n")
                print("\nStopped and disconnected")
        except socket.error:
            pass
        sock.close()
        if livemap is not None:
            try:
                livemap.stdin.close()             # the map window closes by itself
            except (IOError, OSError):
                pass


if __name__ == "__main__":
    main()
