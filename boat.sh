#!/usr/bin/env bash
# Helper to drive the DDBoat from your laptop (made for the VS Code terminal).
#
#   ./boat.sh deploy               copy this repo to the boat (do it after every change)
#   ./boat.sh check [--no-motors]  pre-flight check ON THE BOAT: Arduino, each motor, IMU, GPS (server stopped)
#   ./boat.sh server [--dry-run]   start the motor server ON THE BOAT (Ctrl+C stops it + the motors)
#   ./boat.sh client [options]     keyboard control FROM THIS LAPTOP (q to quit), --map = live map window
#   ./boat.sh fetch                copy the boat's telemetry logs + calibration to ./boat_logs
#   ./boat.sh plot [file.csv]      draw a run from the logs (newest by default), saves a PNG next to it
#   ./boat.sh ssh                  open a shell on the boat
#   ./boat.sh sim [--port N]       virtual boat on THIS laptop (then: BOAT=127.0.0.1 ./boat.sh client --port N)
#   ./boat.sh viz [--set k=v]      simulated boat in a window: drive it with the same keys (fully local)
#   ./boat.sh mission --start "lat, lon" --target "lat, lon"   simulated crossing A -> B -> A (Google Maps points)
#   ./boat.sh test                 run the offline navigation tests
#
# Other boat? ->  BOAT=ue32@172.20.25.2XX ./boat.sh deploy
# Password is asked once, then the connection is reused for 10 minutes.
# Options of server / client / sim are passed through, e.g.  ./boat.sh server --set spin_min=60
set -e

BOAT="${BOAT:-ue32@172.20.25.213}"
REMOTE_DIR="${REMOTE_DIR:-drivers}"          # relative to the home dir on the boat
HERE="$(cd "$(dirname "$0")" && pwd)"

mkdir -p "$HOME/.ssh"
SSH_OPTS=(-o ControlMaster=auto -o "ControlPath=$HOME/.ssh/cm-%C" -o ControlPersist=10m -o ConnectTimeout=8)

case "$1" in
  deploy)
    echo "Copying $HERE -> $BOAT:~/$REMOTE_DIR"
    # logs, calibration and local copies of the logs are never overwritten / uploaded
    COPYFILE_DISABLE=1 tar -C "$HERE" --exclude=.git --exclude=__pycache__ --exclude='*.csv' \
        --exclude=logs --exclude=boat_logs --exclude=sim_results --exclude=nav_calib.json \
        --exclude=docs --exclude=notebooks --exclude=coursework --exclude=data -czf - . \
      | ssh "${SSH_OPTS[@]}" "$BOAT" "mkdir -p $REMOTE_DIR && tar -xzf - -C $REMOTE_DIR"
    echo "Done. Next: ./boat.sh server --dry-run"
    ;;
  server)
    shift
    exec ssh -t "${SSH_OPTS[@]}" "$BOAT" "cd $REMOTE_DIR && python3 server.py $*"
    ;;
  check)
    shift
    exec ssh -t "${SSH_OPTS[@]}" "$BOAT" "cd $REMOTE_DIR && python3 check.py $*"
    ;;
  plot)
    shift
    exec python3 "$HERE/plot_log.py" "$@"
    ;;
  client)
    shift
    exec python3 "$HERE/client.py" "${BOAT#*@}" "$@"
    ;;
  fetch)
    if ssh "${SSH_OPTS[@]}" "$BOAT" "cd $REMOTE_DIR && ls -d logs >/dev/null 2>&1"; then
      mkdir -p "$HERE/boat_logs"
      ssh "${SSH_OPTS[@]}" "$BOAT" "cd $REMOTE_DIR && tar -czf - logs \$(ls nav_calib.json 2>/dev/null)" \
        | tar -xzf - -C "$HERE/boat_logs"
      echo "Copied to $HERE/boat_logs :"
      ls -l "$HERE/boat_logs/logs" | tail -n 8
    else
      echo "No logs on the boat yet (they are written by the real server, not by --dry-run / --sim)."
    fi
    ;;
  ssh)
    exec ssh "${SSH_OPTS[@]}" "$BOAT"
    ;;
  sim)
    shift
    exec python3 "$HERE/server.py" --sim "$@"
    ;;
  viz)
    shift
    exec python3 "$HERE/viz.py" "$@"
    ;;
  mission)
    shift
    exec python3 "$HERE/mission.py" "$@"
    ;;
  viz-web)
    shift
    exec python3 "$HERE/viz_web.py" "$@"
    ;;
  test)
    exec python3 "$HERE/test_nav.py"
    ;;
  *)
    sed -n '2,18p' "$0" | sed 's/^# \{0,1\}//'
    exit 1
    ;;
esac
