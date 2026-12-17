"""Browser visualisation (alternative to viz.py; also works fully offline): drive a SIMULATED boat with the SAME code that runs on the real one.

    python3 viz_web.py [--port 8000] [--no-browser]

Opens http://127.0.0.1:8000 : a top-down map with the boat, its trail, the GPS fixes, the home point
and what the boat *thinks* its heading is. You drive it with the same keys as client.py
(W/S/A/D, SPACE, G, J, L, U, H, B, Z, K, Y). Behind the page runs server.Boat + nav.Navigator on
nav_sim.SimBoat, so what you see here is what nav.py will do on the water (with a made-up boat).

No extra libraries: only the Python standard library.
"""
from __future__ import print_function
import argparse
import json
import os
import sys
import threading
import time
import webbrowser

try:
    from http.server import BaseHTTPRequestHandler, HTTPServer
    from socketserver import ThreadingMixIn
except ImportError:      # python 2
    from BaseHTTPServer import BaseHTTPRequestHandler, HTTPServer
    from SocketServer import ThreadingMixIn

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import simworld
from simworld import World


class ThreadingHTTPServer(ThreadingMixIn, HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


WORLD = None


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def _send(self, code, body, ctype):
        data = body if isinstance(body, bytes) else body.encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            with open(os.path.join(HERE, "viz_web.html"), "rb") as f:
                self._send(200, f.read(), "text/html; charset=utf-8")
        elif self.path.startswith("/state"):
            self._send(200, json.dumps(WORLD.state()), "application/json")
        else:
            self._send(404, "not found", "text/plain")

    def do_POST(self):
        n = int(self.headers.get("Content-Length", 0) or 0)
        body = self.rfile.read(n).decode("utf-8", "ignore") if n else ""
        try:
            if self.path == "/cmd":
                WORLD.command(body.strip())
            elif self.path == "/env":
                WORLD.set_env(json.loads(body or "{}"))
            elif self.path == "/reset":
                WORLD.build()
            elif self.path == "/hand":
                WORLD.hand_turn()
            else:
                self._send(404, "not found", "text/plain")
                return
            self._send(200, "ok", "text/plain")
        except Exception as e:      # never kill the page because of one bad request
            print("request error: %s" % e)
            self._send(400, str(e), "text/plain")


def main():
    global WORLD
    ap = argparse.ArgumentParser(description="Browser visualisation of the simulated DDBoat")
    ap.add_argument("--port", type=int, default=8000)
    ap.add_argument("--no-browser", action="store_true")
    args = ap.parse_args()
    print("Starting the simulated boat (calibrating the gyro, 2 s) ...")
    WORLD = World()
    httpd = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    url = "http://127.0.0.1:%d" % args.port
    print("Open %s   (Ctrl+C to quit)" % url)
    if not args.no_browser:
        try:
            webbrowser.open(url)
        except Exception:
            pass
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\nBye")
    finally:
        WORLD._pump_run = False
        WORLD.boat.stop()
        WORLD.runner.stop()
        httpd.server_close()


if __name__ == "__main__":
    main()
