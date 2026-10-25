#!/usr/bin/env python3
"""Start the viewer server, open the browser and connect the Meca500 bridge.

Usage:
    python3 start.py                        Real robot at 192.168.1.71, http on 8080
    python3 start.py --sim                  Simulated robot
    python3 start.py --ssl                  HTTPS/WSS (needed for a VR headset)
    python3 start.py --robot-ip 10.0.0.5    Any other options go to meca500_bridge.py
    python3 start.py --port 8443 --config other.json

Ctrl+C stops the bridge and the server.
"""

import argparse
import signal
import ssl
import subprocess
import sys
import time
import urllib.request
import webbrowser
from pathlib import Path

ROOT = Path(__file__).resolve().parent


def wait_for_server(url, server, timeout=10.0):
    ctx = ssl.create_default_context()
    ctx.check_hostname = False
    ctx.verify_mode = ssl.CERT_NONE
    deadline = time.time() + timeout
    while time.time() < deadline:
        if server.poll() is not None:
            return False
        try:
            urllib.request.urlopen(url, timeout=1, context=ctx)
            return True
        except Exception:
            time.sleep(0.2)
    return False


def main():
    parser = argparse.ArgumentParser(
        description="Start server + browser + Meca500 bridge",
        epilog="Unrecognised options are passed to meca500_bridge.py")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--config", default="meca500_config.json")
    parser.add_argument("--ssl", action="store_true", help="Use HTTPS/WSS")
    parser.add_argument("--no-browser", action="store_true")
    args, bridge_args = parser.parse_known_args()

    proto, ws_proto = ("https", "wss") if args.ssl else ("http", "ws")
    base = f"{proto}://localhost:{args.port}"

    server_cmd = [sys.executable, "server.py", "--port", str(args.port),
                  "--config", args.config]
    if args.ssl:
        server_cmd.append("--ssl")

    # A kill signal should clean up the same way as leaving normally.
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))

    # Own session so Ctrl+C only reaches the bridge; the server is stopped
    # after the bridge has closed its connection cleanly.
    server = subprocess.Popen(server_cmd, cwd=ROOT, start_new_session=True)
    bridge = None
    try:
        print(f"Waiting for server on port {args.port}...")
        if not wait_for_server(f"{base}/healthz", server):
            print("Server failed to start")
            return 1

        url = f"{base}/?config={Path(args.config).name}"
        if args.no_browser or not webbrowser.open(url):
            print(f"Open {url} in your browser")

        bridge_cmd = [sys.executable, "meca500_bridge.py",
                      "--ws-url", f"{ws_proto}://localhost:{args.port}/ws",
                      *bridge_args]
        bridge = subprocess.Popen(bridge_cmd, cwd=ROOT)
        return bridge.wait()
    except KeyboardInterrupt:
        # The bridge got Ctrl+C too; let it disable the robot and exit.
        if bridge is not None:
            try:
                bridge.wait(timeout=10)
            except subprocess.TimeoutExpired:
                bridge.kill()
        return 0
    finally:
        if bridge is not None and bridge.poll() is None:
            bridge.send_signal(signal.SIGINT)   # bridge stops the robot on SIGINT
            try:
                bridge.wait(timeout=10)
            except subprocess.TimeoutExpired:
                bridge.kill()
        server.terminate()
        try:
            server.wait(timeout=5)
        except subprocess.TimeoutExpired:
            server.kill()


if __name__ == "__main__":
    sys.exit(main())
