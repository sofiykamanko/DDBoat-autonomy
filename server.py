"""DDBoat motor + navigation server -- run this ON THE BOAT.

Listens on a TCP socket for commands from client.py and forwards them to the Arduino
propeller driver. Besides manual driving it can hold a heading, turn by an angle and
bring the boat back to its starting point (see nav.py: gyro + GPS, no compass needed).

Protocol (newline-terminated ASCII lines, client -> boat):
    M <left> <right>    set motor speeds, each in [-MAX_SPEED, MAX_SPEED]   (manual)
    S                   stop everything
    P                   ping / heartbeat (keeps the watchdog alive)
    V 2                 hello: this client understands status lines
    GO <throttle>       drive straight, holding the current heading
    TURN <degrees>      rotate in place, > 0 = right, then stop
    HOME                drive back to the home point
    SHAPE <kind> [m]    draw square / triangle / circle from here (size m: side, or circle diameter)
    GOTO <lat> <lon> [back|stay]   drive to a GPS point (decimal degrees), then home (default) or stop there
    SETHOME            make the current position the home point
    GYROCAL             re-measure the gyro bias (boat must be still, ~2 s)
    SCALECAL            gyro scale calibration, 1st call starts, 2nd finishes (boat turned by hand 360 deg)
    SPINTEST            boat spins on the spot with growing power -> learns spin_min / spin_max
    SET <key> <value>   change a navigation parameter at run time (see NavConfig in nav.py)
Boat -> client (only after "V 2"):
    ST key=value ...    status, 2 times per second
    MSG text            messages for the operator

Safety: manual / GO / TURN stop the motors if the client disconnects or if no message
arrives within WATCHDOG_TIMEOUT seconds. HOME, GOTO and SHAPE keep going when the link is lost
(HOME: that is the point; SHAPE: it stays inside the shape and ends at its start), but they
stop if the GPS is lost, on timeout, or when you send S.

Usage:
    python3 server.py [--host 0.0.0.0] [--port 5000] [--dry-run | --sim]
        --dry-run  print motor commands only (no Arduino, no sensors, manual mode only)
        --sim      simulated boat with simulated IMU + GPS (try everything on a laptop)
        --set k=v  change a navigation parameter, can be repeated (e.g. --set spin_min=60)
Calibrations (gyro scale, spin_min, spin_max) are saved in nav_calib.json next to this file and
loaded at the next start. On the real boat a telemetry CSV is written to logs/ (see --log / --no-log).
"""
from __future__ import print_function
import sys
import os
import time
import socket
import argparse
import threading
import json
import signal

# access to the drivers: works both when this file lives inside the
# drivers-ddboat-v2 repo and when it sits next to a drivers-ddboat-v2 folder
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.append(HERE)
sys.path.append(os.path.join(HERE, 'drivers-ddboat-v2'))

import nav

MAX_SPEED = 255
WATCHDOG_TIMEOUT = 1.0  # seconds without a message before motors are stopped
CONTROL_PERIOD = 0.1    # navigation / motor update loop
CALIB_FILE = os.path.join(HERE, "nav_calib.json")
LOG_HEADER = "t,mode,left,right,yaw,rate,heading,east,north,home_e,home_n,dist,bearing,gps_age,sog,xte,event\n"


class DryRunMotors:
    """Stand-in for the Arduino when testing without the boat."""
    def __init__(self):
        self._last = None

    def send_arduino_cmd_motor(self, left, right):
        if (left, right) != self._last:       # the server repeats commands every second
            print("[dry-run] motors L=%4d R=%4d" % (left, right))
            self._last = (left, right)


class NoSensors(object):
    has_gyro = False
    has_gps = False


def parse_rmc(line):
    """NMEA RMC sentence (GPRMC or GNRMC) -> (lat, lon, sog m/s, cog deg or None), or None.

    $GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6A
    Only sentences with status A (valid fix) are accepted.
    """
    if not (line.startswith("$GPRMC") or line.startswith("$GNRMC")):
        return None
    f = line.split("*")[0].split(",")
    if len(f) < 9 or f[2] != "A" or not f[3] or not f[5]:
        return None
    try:
        sog = float(f[7]) * nav.KNOT if f[7] else 0.0
        cog = float(f[8]) if f[8] else None
        return (nav.nmea_to_deg(float(f[3]), f[4]), nav.nmea_to_deg(float(f[5]), f[6]), sog, cog)
    except ValueError:
        return None


class HwSensors(object):
    """Real IMU gyro + GPS (RMC messages). Missing hardware just disables the nav features."""
    has_gyro = False
    has_gps = False

    def __init__(self):
        self.imu = None
        self.gps = None
        self._imu_lock = threading.Lock()
        try:
            import imu9_driver_v2
            self.imu = imu9_driver_v2.Imu9IO()
            self.has_gyro = True
        except Exception as e:
            print("IMU not available (%s): GO / TURN / HOME disabled" % e)
        try:
            import gps_driver_v2
            self.gps = gps_driver_v2.GpsIO()
            self.has_gps = True
        except Exception as e:
            print("GPS not available (%s): HOME disabled" % e)

    def gyro_z_dps(self):
        with self._imu_lock:
            raw = self.imu.read_gyro_raw()[2]
        return raw * nav.GYRO_DPS_PER_LSB

    def read_gps(self):
        ok, line = self.gps.read_non_blocking(0.2)     # any NMEA sentence
        if not ok:
            return None
        return parse_rmc(line)


def clamp_cmd(v):
    return max(-MAX_SPEED, min(MAX_SPEED, int(v)))


class Boat(object):
    """Glue between the sockets, the navigator, the sensors and the motors."""

    def __init__(self, motors, sensors, navigator):
        self.motors = motors
        self.sensors = sensors
        self.nav = navigator
        self.nav.has_gyro = sensors.has_gyro
        self.nav.has_gps = sensors.has_gps
        self.lock = threading.Lock()
        self.running = True
        self.last_msg = time.monotonic()
        self._sent = None
        self._t_sent = 0.0
        self._threads = []
        self.events = []
        self.calib_path = CALIB_FILE
        self.verbose = True              # print the 1 Hz status line while GO / TURN / HOME run
        self._log = None
        self._t_log0 = 0.0
        self._t_flush = 0.0

    # --------------------------------------------------------- files
    def load_calib(self):
        if not self.calib_path:
            return
        try:
            with open(self.calib_path) as f:
                d = json.load(f)
            self.nav.apply_calib(d)
            print("Loaded calibration from %s: %s" % (self.calib_path, self.nav.get_calib()))
        except IOError:
            pass
        except ValueError as e:
            print("Ignoring unreadable %s (%s)" % (self.calib_path, e))

    def save_calib(self, d):
        if not self.calib_path:
            print("[nav] calibration (simulation, not saved): %s" % (d,))
            return
        try:
            with open(self.calib_path, "w") as f:
                json.dump(d, f)
            print("[nav] calibration saved: %s" % (d,))
        except IOError as e:
            print("cannot save calibration: %s" % e)

    def open_log(self, log_dir):
        try:
            if not os.path.isdir(log_dir):
                os.makedirs(log_dir)
            path = os.path.join(log_dir, time.strftime("nav_%Y%m%d_%H%M%S.csv"))
            self._log = open(path, "w")
            self._log.write(LOG_HEADER)
            self._t_log0 = time.monotonic()
            print("Logging to %s" % path)
        except (IOError, OSError) as e:
            self._log = None
            print("cannot open the log file (%s): continuing without log" % e)

    def _log_row(self, t, left, right, tel, events):
        if self._log is None:
            return
        try:
            cells = ["%.2f" % (t - self._t_log0), tel[0], str(left), str(right)]
            cells += ["" if v is None else str(v) for v in tel[1:]]
            cells.append(";".join(events).replace(",", " "))
            self._log.write(",".join(cells) + "\n")
            if t - self._t_flush > 1.0:
                self._log.flush()
                self._t_flush = t
        except (IOError, OSError, ValueError) as e:
            print("log error (%s): logging stopped" % e)
            self._log = None

    # ------------------------------------------------------------ threads
    def start(self):
        loops = [self._control_loop]
        if self.sensors.has_gyro:
            loops.append(self._imu_loop)
        if self.sensors.has_gps:
            loops.append(self._gps_loop)
        for fn in loops:
            th = threading.Thread(target=fn)
            th.daemon = True
            th.start()
            self._threads.append(th)

    def stop(self):
        self.running = False
        for th in self._threads:
            th.join(1.0)
        self._send(0, 0)
        if self._log is not None:
            try:
                self._log.close()
            except (IOError, OSError):
                pass

    def _imu_loop(self):
        last = time.monotonic()
        while self.running:
            try:
                gz = self.sensors.gyro_z_dps()
            except Exception as e:
                print("IMU read error: %s" % e)
                time.sleep(0.2)
                last = time.monotonic()
                continue
            now = time.monotonic()
            with self.lock:
                self.nav.on_gyro(gz, now - last)
            last = now
            time.sleep(0.02)

    def _gps_loop(self):
        while self.running:
            try:
                fix = self.sensors.read_gps()
            except Exception as e:
                print("GPS read error: %s" % e)
                time.sleep(0.5)
                continue
            if fix is None:
                time.sleep(0.05)
                continue
            with self.lock:
                self.nav.on_gps(fix[0], fix[1], fix[2], fix[3], time.monotonic())

    def _send(self, left, right):
        try:
            self.motors.send_arduino_cmd_motor(left, right)
        except Exception as e:
            print("motor command error: %s" % e)

    def _control_loop(self):
        t_log = 0.0
        while self.running:
            t_loop = time.monotonic()
            with self.lock:
                if self.nav.mode in ("MANUAL", "GO", "TURN", "SPINTEST") and t_loop - self.last_msg > WATCHDOG_TIMEOUT:
                    if self.nav.mode != "MANUAL" or self.nav.manual != (0, 0):
                        print("Watchdog timeout -> stopping motors")
                    self.nav.command_stop("link lost: stopped")
                left, right = self.nav.step(t_loop)
                ev = self.nav.pop_events()
                mode = self.nav.mode
                status = self.nav.status(t_loop)
                tel = self.nav.telemetry(t_loop)
                calib = None
                if self.nav.calib_changed:
                    calib = self.nav.get_calib()
                    self.nav.calib_changed = False
            if (left, right) != self._sent or t_loop - self._t_sent > 1.0:
                if (left, right) != self._sent and mode == "MANUAL":
                    print("L=%4d R=%4d" % (left, right))
                self._send(left, right)
                self._sent = (left, right)
                self._t_sent = t_loop
            self._log_row(t_loop, left, right, tel, ev)
            if calib is not None:
                self.save_calib(calib)
            for e in ev:
                print("[nav] %s" % e)
                self.events.append(e)
            del self.events[:-50]
            if self.verbose and mode not in ("IDLE", "MANUAL") and t_loop - t_log > 1.0:
                print("[nav] %s L=%d R=%d" % (status, left, right))
                t_log = t_loop
            time.sleep(max(0.0, CONTROL_PERIOD - (time.monotonic() - t_loop)))

    # ----------------------------------------------------------- commands
    def touch(self):
        self.last_msg = time.monotonic()

    def client_lost(self):
        """Client disconnected: stop, unless the boat is on its way home or drawing a shape."""
        with self.lock:
            if self.nav.mode not in ("HOME", "SHAPE", "GOTO"):
                self.nav.command_stop()
            else:
                print("Client gone, but the boat keeps going (%s)" % self.nav.mode)

    def status_line(self):
        with self.lock:
            return "ST " + self.nav.status(time.monotonic())

    def pop_events(self):
        ev, self.events = self.events, []
        return ev

    def calibrate_gyro(self, seconds=2.0):
        """Measure the gyro bias with the boat sitting still. Returns (ok, message)."""
        if not self.sensors.has_gyro:
            return False, "no gyro (IMU not available)"
        with self.lock:
            if self.nav.mode in ("GO", "TURN", "HOME", "SPINTEST", "SHAPE", "GOTO"):
                return False, "stop first (SPACE), then calibrate"
        vals = []
        t_end = time.monotonic() + seconds
        try:
            while time.monotonic() < t_end:
                vals.append(self.sensors.gyro_z_dps())
                time.sleep(0.02)
        except Exception as e:
            return False, "gyro read error: %s" % e
        mean = sum(vals) / len(vals)
        std = (sum((v - mean) ** 2 for v in vals) / len(vals)) ** 0.5
        if std > 2.0:
            return False, "boat is moving (noise %.1f dps): keep it still and retry" % std
        with self.lock:
            self.nav.est.set_bias(mean)
        return True, "gyro calibrated (bias %.2f dps, noise %.2f dps)" % (mean, std)

    def handle_line(self, line):
        """Execute one client line. Returns (list of reply lines, client_understands_status)."""
        parts = line.decode("ascii", "ignore").split()
        if not parts:
            return [], False
        cmd = parts[0].upper()
        self.touch()
        now = time.monotonic()
        reply = []
        hello = False
        try:
            if cmd == "M" and len(parts) == 3:
                with self.lock:
                    self.nav.command_manual(clamp_cmd(parts[1]), clamp_cmd(parts[2]))
            elif cmd == "S":
                with self.lock:
                    self.nav.command_stop("stopped")
            elif cmd == "P":
                pass
            elif cmd == "V":
                hello = True
            elif cmd == "GO" and len(parts) == 2:
                with self.lock:
                    ok, msg = self.nav.command_go(int(parts[1]), now)
                    if not ok:
                        self.nav.command_stop()   # refused order = stop, never keep the old command
                reply.append("MSG " + msg)
            elif cmd == "TURN" and len(parts) == 2:
                with self.lock:
                    ok, msg = self.nav.command_turn(int(float(parts[1])), now)
                    if not ok:
                        self.nav.command_stop()
                reply.append("MSG " + msg)
            elif cmd == "HOME":
                with self.lock:
                    ok, msg = self.nav.command_home(now)
                    if not ok:
                        self.nav.command_stop()
                reply.append("MSG " + msg)
            elif cmd == "GOTO" and len(parts) in (3, 4):
                with self.lock:
                    back = not (len(parts) == 4 and parts[3].lower() == "stay")
                    ok, msg = self.nav.command_goto(float(parts[1]), float(parts[2]), now, back)
                    if not ok:
                        self.nav.command_stop()   # refused order = stop
                reply.append("MSG " + msg)
            elif cmd == "SHAPE" and len(parts) in (2, 3):
                with self.lock:
                    size = float(parts[2]) if len(parts) == 3 else None
                    ok, msg = self.nav.command_shape(parts[1], size, now)
                    if not ok:
                        self.nav.command_stop()   # refused order = stop
                reply.append("MSG " + msg)
            elif cmd == "SETHOME":
                with self.lock:
                    ok, msg = self.nav.set_home_here(now)
                reply.append("MSG " + msg)
            elif cmd == "GYROCAL":
                ok, msg = self.calibrate_gyro()
                reply.append("MSG " + msg)
            elif cmd == "SCALECAL":
                with self.lock:
                    ok, msg = self.nav.toggle_scale_cal()
                reply.append("MSG " + msg)
            elif cmd == "SPINTEST":
                with self.lock:
                    ok, msg = self.nav.command_spintest(now)
                    if not ok:
                        self.nav.command_stop()
                reply.append("MSG " + msg)
            elif cmd == "SET" and len(parts) == 3:
                with self.lock:
                    ok, msg = self.nav.set_param(parts[1], parts[2])
                reply.append("MSG " + ("set " + msg if ok else msg))
            else:
                print("Unknown command: %r" % (line,))
        except ValueError:
            print("Bad command: %r" % (line,))
        for r in reply:
            print("[nav] %s" % r[4:])
        return reply, hello


def handle_client(conn, addr, boat):
    print("Client connected: %s" % (addr,))
    conn.settimeout(0.25)
    boat.touch()
    buf = b""
    wants_status = False
    t_status = 0.0
    try:
        while True:
            try:
                data = conn.recv(1024)
            except socket.timeout:
                data = None
            if data is not None:
                if not data:
                    break  # client closed the connection
                buf += data
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    reply, hello = boat.handle_line(line)
                    wants_status = wants_status or hello
                    if wants_status:
                        for r in reply:
                            conn.sendall((r + "\n").encode("ascii", "ignore"))
            if wants_status:
                for e in boat.pop_events():
                    conn.sendall(("MSG " + e + "\n").encode("ascii", "ignore"))
                if time.monotonic() - t_status > 0.5:
                    conn.sendall((boat.status_line() + "\n").encode("ascii", "ignore"))
                    t_status = time.monotonic()
    except socket.error:  # connection reset / broken pipe
        pass
    finally:
        boat.client_lost()
        conn.close()
        print("Client disconnected: %s" % (addr,))


def main():
    parser = argparse.ArgumentParser(description="DDBoat motor + navigation server")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=5000)
    parser.add_argument("--dry-run", action="store_true",
                        help="print motor commands instead of driving the Arduino (manual mode only)")
    parser.add_argument("--sim", action="store_true",
                        help="simulated boat + IMU + GPS, to try everything without hardware")
    parser.add_argument("--auto-max", type=int, default=120,
                        help="max motor command used by GO / TURN / HOME (default 120, max 255)")
    parser.add_argument("--cruise", type=int, default=80,
                        help="forward command used by HOME and by the client's G key (default 80)")
    parser.add_argument("--arrive-radius", type=float, default=4.0,
                        help="HOME stops inside this distance from the home point, meters")
    parser.add_argument("--min-cog-speed", type=float, default=0.5,
                        help="GPS course is trusted above this speed, m/s")
    parser.add_argument("--set", action="append", default=[], metavar="KEY=VALUE",
                        help="set a navigation parameter, e.g. --set spin_min=60 (can be repeated)")
    parser.add_argument("--log", action="store_true", help="write the telemetry CSV (default: on for the real boat)")
    parser.add_argument("--no-log", action="store_true", help="do not write the telemetry CSV")
    parser.add_argument("--log-dir", default=os.path.join(HERE, "logs"))
    args = parser.parse_args()

    runner = None
    if args.sim:
        import nav_sim
        motors = sensors = nav_sim.SimBoat(heading=90.0)
        runner = nav_sim.SimRunner(motors)
        runner.start()
        print("SIMULATION: virtual boat, virtual IMU + GPS")
    elif args.dry_run:
        motors, sensors = DryRunMotors(), NoSensors()
    else:
        import arduino_driver_v2 as arddrv
        motors = arddrv.ArduinoIO()
        sensors = HwSensors()

    cfg = nav.NavConfig(auto_max=min(255, args.auto_max), cruise=min(255, args.cruise),
                        arrive_radius=args.arrive_radius, min_cog_speed=args.min_cog_speed)
    boat = Boat(motors, sensors, nav.Navigator(cfg))
    if args.sim:
        boat.calib_path = None            # never mix simulated calibrations into the real ones
    motors.send_arduino_cmd_motor(0, 0)
    boat.load_calib()
    for item in args.set:
        key, _, value = item.partition("=")
        ok, msg = boat.nav.set_param(key.strip(), value.strip())
        print(("set " + msg) if ok else ("--set ignored: " + msg))
    boat.nav.calib_changed = False        # values from the command line are not saved
    if args.log or not (args.no_log or args.sim or args.dry_run):
        boat.open_log(args.log_dir)
    boat.start()

    if sensors.has_gyro:
        print("Calibrating gyro, keep the boat still ...")
        time.sleep(0.3)
        ok, msg = boat.calibrate_gyro()
        print(msg)
        if not ok:
            print("(GO / TURN / HOME need it: press Z in the client when the boat is still)")

    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((args.host, args.port))
    srv.listen(1)
    print("Listening on %s:%d" % (args.host, args.port))

    # The server is usually started through ssh from the laptop. If that ssh session dies
    # (terminal closed, laptop gone), the server gets SIGHUP: stop the motors cleanly instead
    # of dying with the last motor command still applied.
    def _hangup(signum, frame):
        raise KeyboardInterrupt
    for sig in (signal.SIGHUP, signal.SIGTERM):
        try:
            signal.signal(sig, _hangup)
        except (AttributeError, ValueError):
            pass

    try:
        while True:
            conn, addr = srv.accept()
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            handle_client(conn, addr, boat)  # one pilot at a time
    except KeyboardInterrupt:
        try:
            print("\nShutting down, motors stopped")
        except (IOError, OSError):
            pass                         # the terminal may already be gone
    finally:
        boat.stop()
        if runner:
            runner.stop()
            e, n = motors.position()
            print("SIMULATION: the virtual boat ends %.1f m from where it started" % (e * e + n * n) ** 0.5)
        srv.close()


if __name__ == "__main__":
    main()
