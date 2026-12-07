"""Finite laptop pose requests and a Pi-side freshness check. Python 3.9+."""
import argparse
import json
import math
import secrets
import socket
import threading
import time

PORT = 45678
PERIOD_S = 0.05
LEASE_S = 0.25


class PoseLink:
    """One operator through a loopback SSH forward. Times use the Pi's clock."""

    def __init__(self, port=PORT):
        self.listener = socket.create_server(("127.0.0.1", port), backlog=1)
        self.lock = threading.Lock()
        self.latest = None
        self.session = 0

    def read(self):
        with self.lock:
            if self.latest and time.monotonic() < self.latest[0]:
                return self.session, self.latest[1]
        return None

    def serve(self):
        while True:
            connection, _ = self.listener.accept()
            with self.lock:
                self.session += 1
            try:
                with connection, connection.makefile("rb") as stream:
                    connection.settimeout(LEASE_S)
                    while True:
                        issued = time.monotonic()
                        challenge = secrets.token_hex(8)
                        connection.sendall((challenge + "\n").encode())
                        line = stream.readline(512)
                        if not line or not line.endswith(b"\n"):
                            break
                        echoed, values = json.loads(line)
                        if echoed != challenge or not isinstance(values, list) or len(values) != 6:
                            break
                        if any(type(v) not in (float, int) or not math.isfinite(v) for v in values):
                            break
                        expiry = issued + LEASE_S
                        if time.monotonic() >= expiry:
                            break
                        with self.lock:
                            self.latest = expiry, tuple(values)
                        time.sleep(max(0, issued + PERIOD_S - time.monotonic()))
            except (ValueError, TypeError, OverflowError, OSError):
                pass
            finally:
                with self.lock:
                    self.latest = None

    def start(self):
        threading.Thread(target=self.serve, daemon=True).start()


def send(port, pose, seconds):
    if not math.isfinite(seconds) or seconds <= 0 or not all(map(math.isfinite, pose)):
        raise ValueError("Duration must be positive and pose values must be finite")
    with socket.create_connection(("127.0.0.1", port), timeout=2) as conn, conn.makefile("rb") as stream:
        end = time.monotonic() + seconds
        count = 0
        while time.monotonic() < end:
            line = stream.readline(64)
            if not line or not line.endswith(b"\n"):
                raise ConnectionError("Pi receiver disconnected")
            if time.monotonic() >= end:
                break
            conn.sendall((json.dumps([line.decode().strip(), pose], allow_nan=False) + "\n").encode())
            count += 1
    return count


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    actions = parser.add_subparsers(dest="action", required=True)
    bench = actions.add_parser("bench", help="Display fresh targets and lost links on the Pi")
    bench.add_argument("--port", type=int, default=PORT)
    operator = actions.add_parser("send", help="Send one time-limited pose via the SSH forward")
    operator.add_argument("--port", type=int, default=PORT)
    operator.add_argument("--seconds", type=float, default=3.0)
    operator.add_argument("pose", nargs=6, type=float, metavar="VALUE",
                          help="north east down [m] roll pitch yaw [deg]; absolute local NED")
    args = parser.parse_args()
    if args.action == "send":
        print(f"Sent {send(args.port, args.pose, args.seconds)} responses")
        return
    link = PoseLink(args.port)
    link.start()
    last = False
    while True:
        sample = link.read()
        if sample != last:
            print(f"Session and pose: {sample}" if sample else "No fresh pose", flush=True)
            last = sample
        time.sleep(0.02)


if __name__ == "__main__":
    main()
