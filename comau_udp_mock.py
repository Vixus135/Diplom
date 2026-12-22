"""Send synthetic packets ONLY to local mock UDP bridge."""
import argparse
import math
import secrets
import socket
import time

from comau_telemetry import (PORT, MASK32, MOCK, VALID_FLAGS, LINK_OK,
                             MODULE_OK, SAMPLE_VALID, Frame, encode)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=PORT)
    parser.add_argument("--fault", choices=("none", "link", "module", "sample"),
                        default="none", help="simulate an invalid telemetry stream")
    parser.add_argument("--fault-after", type=float, default=5.0)
    args = parser.parse_args()
    if not math.isfinite(args.fault_after) or args.fault_after < 0:
        parser.error("--fault-after must be finite and nonnegative")
    session = secrets.randbelow(MASK32) + 1
    seq = 0
    start = time.monotonic()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        print(f"MOCK UDP 127.0.0.1:{args.port}, session={session}; Ctrl+C to stop", flush=True)
        try:
            while True:
                elapsed = time.monotonic() - start
                flags = VALID_FLAGS | MOCK
                if elapsed >= args.fault_after:
                    flags &= ~{"none": 0, "link": LINK_OK, "module": MODULE_OK,
                               "sample": SAMPLE_VALID}[args.fault]
                si = (0.4 * math.sin(elapsed), 0.3 * math.cos(elapsed),
                      0.05 + 0.03 * math.sin(elapsed), 0.8 * math.sin(elapsed * 0.7))
                raw = tuple(round(v * 1_000_000) for v in si)
                sock.sendto(encode(Frame(session, seq, flags, raw)), ("127.0.0.1", args.port))
                seq = (seq + 1) & MASK32
                time.sleep(0.1)
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
