"""Receive-only console display of fresh RBT2/RBT3 snapshots (no ROS required)."""
import argparse
import json
import time
from comau_telemetry import PORT, TelemetryGate, UDPReceiver


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bind", required=True, help="Local Ethernet address")
    parser.add_argument("--source", required=True, help="Expected PLC Ethernet address")
    parser.add_argument("--port", type=int, default=PORT)
    args = parser.parse_args()
    gate = TelemetryGate(mock=False, expected_ip=args.source)
    receiver = UDPReceiver(args.bind, args.port, gate)
    last = None
    try:
        while True:
            receiver.poll()
            status = gate.status(time.monotonic())
            key = status["session"], status["sequence"], status["state"]
            if key != last:
                print(json.dumps(status, ensure_ascii=False), flush=True)
                last = key
            time.sleep(.02)
    except KeyboardInterrupt:
        pass
    finally:
        receiver.close()


if __name__ == "__main__":
    main()
