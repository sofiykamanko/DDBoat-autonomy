"""Pre-flight check -- run this ON THE BOAT (./boat.sh check from the laptop).

Checks, one after the other, and prints a short verdict for each:
  1. that server.py is NOT running (both need the Arduino)
  2. Arduino: which port, does it answer, does it accept a motor command
  3. motors: LEFT alone, RIGHT alone, then both (you watch and answer y/n)  [--no-motors skips]
  4. IMU: gyro noise / bias, accelerometer (gravity), magnetometer present
  5. GPS: NMEA sentences arriving, valid fix, satellites, HDOP

    python3 check.py [--no-motors] [--power 70] [--gps-time 15]
"""
from __future__ import print_function
import argparse
import math
import os
import socket
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

RESULTS = []


def say(text):
    print(text)
    sys.stdout.flush()


def verdict(name, ok, info=""):
    RESULTS.append((name, ok, info))
    say("   -> %s %s %s" % ("OK  " if ok else ("??  " if ok is None else "FAIL"), name, info))


def ask(question):
    try:
        a = input("   %s [y/n] " % question).strip().lower()
    except EOFError:
        return None
    return a.startswith("y") or a.startswith("т") or a.startswith("д")


def server_running(port=5000):
    try:
        s = socket.create_connection(("127.0.0.1", port), timeout=0.5)
        s.close()
        return True
    except (socket.error, OSError):
        return False


def check_arduino(args):
    say("\n[2] Arduino (motor board)")
    try:
        import arduino_driver_v2 as arddrv
        ard = arddrv.ArduinoIO()
    except Exception as e:
        verdict("Arduino", False, "cannot open it: %s" % e)
        return None
    if ard.arduino is None:
        verdict("Arduino", False, "no serial port opened (/dev/ttyV0 and /dev/ttyACM0 both failed)")
        return None
    say("   port: %s" % getattr(ard.arduino, "port", "?"))
    try:
        ard.send_arduino_cmd_motor(0, 0)
        time.sleep(0.2)
        reply = ard.get_arduino_cmd_motor(timeout=1.0)
    except Exception as e:
        reply = None
        say("   query error: %s" % e)
    if reply:
        verdict("Arduino answers", True, "(motor command it holds: %r)" % reply)
    else:
        verdict("Arduino answers", False, "no reply to 'C;' within 1 s: commands may not reach the motors "
                                          "(check the Arduino USB cable / power, or reboot the boat)")
    try:
        rc = ard.get_arduino_rc_chan(timeout=1.0)
        if rc:
            say("   RC channels (radio remote, if any): %r" % rc)
    except Exception:
        pass
    return ard


def run_motor(ard, left, right, seconds):
    t_end = time.time() + seconds
    while time.time() < t_end:              # repeat: some firmwares stop the motors without fresh commands
        ard.send_arduino_cmd_motor(left, right)
        time.sleep(0.1)
    ard.send_arduino_cmd_motor(0, 0)


def check_motors(ard, args):
    say("\n[3] Motors (power %d of 255). KEEP HANDS AWAY FROM THE PROPELLERS." % args.power)
    if ard is None:
        verdict("motors", None, "skipped: no Arduino")
        return
    if args.no_motors:
        verdict("motors", None, "skipped (--no-motors)")
        return
    a = ask("Ready to spin the propellers for a few seconds?")
    if not a:
        verdict("motors", None, "skipped by you")
        return
    try:
        q = ard.get_arduino_cmd_motor(timeout=0.5)
        say("   (before: Arduino holds %r)" % q)
        say("   LEFT propeller only, forward, 2 s ...")
        ard.send_arduino_cmd_motor(args.power, 0)
        time.sleep(0.15)
        held = ard.get_arduino_cmd_motor(timeout=0.5)
        run_motor(ard, args.power, 0, 1.85)
        say("   (Arduino reported %r while the LEFT one should spin)" % held)
        left = ask("Did ONLY the LEFT propeller spin?")
        say("   RIGHT propeller only, forward, 2 s ...")
        run_motor(ard, 0, args.power, 2.0)
        right = ask("Did ONLY the RIGHT propeller spin?")
        say("   BOTH forward, 2 s ...")
        run_motor(ard, args.power, args.power, 2.0)
        both = ask("Did both spin and push the boat FORWARD (water goes backwards)?")
    finally:
        ard.send_arduino_cmd_motor(0, 0)
    if left and right and both:
        verdict("motors", True, "left, right and forward direction correct")
    elif left is False and right is False and both is False:
        verdict("motors", False, "nothing spins: motor battery / power switch / ESCs. Try --power 100. "
                                 "If the Arduino did not answer above, it is the link to the Arduino")
    else:
        hint = []
        if left is False or right is False:
            hint.append("LEFT/RIGHT swapped or one motor dead (if swapped: TURN and shapes will turn the wrong way)")
        if both is False:
            hint.append("one propeller turns backwards (wiring / propeller mounted reversed)")
        verdict("motors", False, "; ".join(hint) or "see your answers above")


def check_imu():
    say("\n[4] IMU (gyro / accelerometer / magnetometer)")
    try:
        import imu9_driver_v2
        imu = imu9_driver_v2.Imu9IO()
    except Exception as e:
        verdict("IMU", False, "not available: %s (GO / TURN / HOME / shapes need it)" % e)
        return
    say("   keep the boat still for 2 s ...")
    gz, acc, mag = [], [], []
    t_end = time.time() + 2.0
    try:
        while time.time() < t_end:
            gz.append(imu.read_gyro_raw()[2] * 0.070)
            acc.append(imu.read_accel_raw())
            mag.append(imu.read_mag_raw())
            time.sleep(0.02)
    except Exception as e:
        verdict("IMU", False, "read error: %s" % e)
        return
    n = len(gz)
    mean = sum(gz) / n
    std = math.sqrt(sum((g - mean) ** 2 for g in gz) / n)
    verdict("gyro", std < 2.0 and abs(mean) < 20.0,
            "(bias %.2f deg/s, noise %.2f deg/s%s)" % (mean, std, ", boat moving?" if std >= 2.0 else ""))
    a = [sum(v[i] for v in acc) / n for i in range(3)]
    verdict("accelerometer", math.sqrt(sum(x * x for x in a)) > 1000,
            "(raw mean %d %d %d: gravity should show on one axis)" % tuple(a))
    m = [sum(v[i] for v in mag) / n for i in range(3)]
    verdict("magnetometer", any(abs(x) > 50 for x in m), "(raw mean %d %d %d, not used by navigation)" % tuple(m))


def check_gps(args):
    say("\n[5] GPS (needs open sky; first fix can take a few minutes after power-on)")
    try:
        import gps_driver_v2
        gps = gps_driver_v2.GpsIO()
    except Exception as e:
        verdict("GPS", False, "not available: %s (HOME / shapes need it)" % e)
        return
    import server
    n_lines = 0
    fix = None
    sats = hdop = None
    t_end = time.time() + args.gps_time
    while time.time() < t_end:
        try:
            ok, line = gps.read_non_blocking(0.2)
        except Exception:
            continue
        if not ok:
            continue
        n_lines += 1
        line = line.strip()
        r = server.parse_rmc(line)
        if r:
            fix = r
        if line[3:6] == "GGA":
            f = line.split("*")[0].split(",")
            if len(f) > 8:
                sats = f[7] or sats
                hdop = f[8] or hdop
        if fix and sats is not None and time.time() > t_end - args.gps_time + 3:
            break
    if n_lines == 0:
        verdict("GPS", False, "no data at all from the GPS (cable / module / /dev/ttyGPS0)")
        return
    if not fix:
        verdict("GPS fix", False, "%d sentences but no valid fix yet: go under open sky and wait" % n_lines)
        return
    info = "(lat %.6f lon %.6f" % (fix[0], fix[1])
    if sats is not None:
        info += ", %s satellites" % sats
    if hdop is not None:
        info += ", HDOP %s" % hdop
    info += ")"
    good = True
    try:
        good = hdop is None or float(hdop) < 2.5
    except ValueError:
        pass
    verdict("GPS fix", True if good else None, info + ("" if good else " HDOP high: positions will be poor"))


def main():
    ap = argparse.ArgumentParser(description="DDBoat pre-flight check (run on the boat)")
    ap.add_argument("--no-motors", action="store_true", help="do not spin the propellers")
    ap.add_argument("--power", type=int, default=70, help="motor command for the propeller test (default 70)")
    ap.add_argument("--gps-time", type=float, default=15.0, help="seconds to listen to the GPS")
    args = ap.parse_args()
    args.power = max(20, min(150, args.power))

    say("[1] server.py running?")
    if server_running():
        say("   -> server.py is running: stop it first (Ctrl+C in its terminal), it holds the Arduino.")
        sys.exit(1)
    say("   -> OK   not running")
    ard = None
    try:
        ard = check_arduino(args)
        check_motors(ard, args)
        check_imu()
        check_gps(args)
    finally:
        if ard is not None:
            try:
                ard.send_arduino_cmd_motor(0, 0)
            except Exception:
                pass
    say("\n===== summary =====")
    for name, ok, info in RESULTS:
        say("%s %-16s %s" % ("OK  " if ok else ("??  " if ok is None else "FAIL"), name, info))


if __name__ == "__main__":
    main()
