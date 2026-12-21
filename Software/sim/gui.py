#!/usr/bin/env python3
"""Graphical web UI server for the Redoubot C simulator."""

import argparse
import json
import os
import subprocess
import threading
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

SIM_DIR = os.path.dirname(os.path.abspath(__file__))
SIM_BIN = os.path.join(SIM_DIR, "redoubot_sim")
HTML_PATH = os.path.join(SIM_DIR, "gui.html")


class SimBridge:
    def __init__(self, binary_path: str):
        self.binary_path = binary_path
        self.lock = threading.Lock()
        self.logs = []
        self.last_state = None
        self.proc = None
        self._start()

    def _start(self):
        self.proc = subprocess.Popen(
            [self.binary_path, "--server"],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
        )
        self.last_state = self._read_until_json()

    def _read_until_json(self):
        while True:
            line = self.proc.stdout.readline()
            if not line:
                raise RuntimeError("Simulator process exited unexpectedly")
            line = line.strip()
            if line.startswith("JSON:"):
                return json.loads(line[5:])
            if line:
                self.logs.append(line)
                if len(self.logs) > 80:
                    self.logs = self.logs[-80:]

    def send_cmd(self, cmd: str):
        with self.lock:
            self.proc.stdin.write(cmd.strip() + "\n")
            self.proc.stdin.flush()
            state = self._read_until_json()
            self.last_state = state
            return {"state": state, "logs": self.logs[-30:]}

    def close(self):
        with self.lock:
            if self.proc and self.proc.poll() is None:
                try:
                    self.proc.stdin.write("quit\n")
                    self.proc.stdin.flush()
                    self.proc.wait(timeout=2)
                except Exception:
                    self.proc.kill()


def make_handler(bridge: SimBridge):
    with open(HTML_PATH, "r", encoding="utf-8") as f:
        html_bytes = f.read().encode("utf-8")

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format, *args):
            pass

        def _send_json(self, code: int, payload: dict):
            body = json.dumps(payload).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/" or self.path == "/index.html":
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(html_bytes)))
                self.end_headers()
                self.wfile.write(html_bytes)
            elif self.path == "/api/state":
                try:
                    res = bridge.send_cmd("state")
                    self._send_json(200, res)
                except Exception as exc:
                    self._send_json(500, {"error": str(exc)})
            else:
                self.send_response(404)
                self.end_headers()

        def do_POST(self):
            if self.path == "/api/cmd":
                length = int(self.headers.get("Content-Length", "0"))
                raw = self.rfile.read(length) if length > 0 else b"{}"
                try:
                    data = json.loads(raw.decode("utf-8"))
                    cmd = str(data.get("cmd", "state"))
                    res = bridge.send_cmd(cmd)
                    self._send_json(200, res)
                except Exception as exc:
                    self._send_json(500, {"error": str(exc)})
            else:
                self.send_response(404)
                self.end_headers()

    return Handler


def main():
    parser = argparse.ArgumentParser(description="Redoubot Simulator Graphical Interface")
    parser.add_argument("--port", type=int, default=8765, help="HTTP port (default: 8765)")
    parser.add_argument("--host", default="127.0.0.1", help="Bind host (default: 127.0.0.1)")
    parser.add_argument("--no-browser", action="store_true", help="Do not auto-open browser")
    args = parser.parse_args()

    if not os.path.exists(SIM_BIN):
        raise SystemExit(f"Simulator binary not found at {SIM_BIN}. Run: make -f sim/Makefile")

    bridge = SimBridge(SIM_BIN)
    server = ThreadingHTTPServer((args.host, args.port), make_handler(bridge))
    url = f"http://{args.host}:{args.port}"
    print(f"Redoubot Simulator GUI running at {url}  (Ctrl+C to stop)")

    if not args.no_browser:
        threading.Timer(0.4, lambda: webbrowser.open(url)).start()

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nShutting down...")
    finally:
        server.server_close()
        bridge.close()


if __name__ == "__main__":
    main()
