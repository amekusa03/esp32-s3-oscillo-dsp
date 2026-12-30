#!/usr/bin/env python3
"""
High-speed USB-Serial/JTAG PSRAM CSV capture tool for esp32-s3-oscillo-dsp (Issue #8).

Usage:
  python3 tools/usb_capture.py --port /dev/ttyACM1 --out capture.csv
"""

import argparse
import sys
import time
import serial


def main() -> int:
    ap = argparse.ArgumentParser(description="Capture PSRAM waveform snapshot over ESP32-S3 USB.")
    ap.add_argument("--port", default="/dev/ttyACM1", help="Serial port (e.g. /dev/ttyACM0 or /dev/ttyACM1)")
    ap.add_argument("--out", default="usb_capture.csv", help="Output CSV file path")
    ap.add_argument("--timeout", type=float, default=15.0, help="Max wait seconds")
    args = ap.parse_args()

    print(f"Connecting to {args.port} ...")
    ser = serial.Serial(args.port, 115200, timeout=0.2, write_timeout=1.0)
    time.sleep(0.1)
    ser.reset_input_buffer()

    print("Requesting PSRAM CSV dump over USB ('d') ...")
    ser.write(b"d\n")
    ser.flush()

    in_csv = False
    rows = []
    header_meta = ""
    t0 = time.time()

    while time.time() - t0 < args.timeout:
        line = ser.readline().decode("utf-8", errors="replace").strip()
        if not line:
            continue
        if line.startswith("===CSV_BEGIN"):
            in_csv = True
            header_meta = line
            print(f"Receiving: {header_meta}")
            continue
        if line.startswith("===CSV_END==="):
            break
        if in_csv:
            rows.append(line)

    ser.close()

    if not rows:
        print("ERROR: No CSV data received within timeout.", file=sys.stderr)
        return 1

    with open(args.out, "w", encoding="utf-8") as f:
        f.write(f"# {header_meta}\n")
        for r in rows:
            f.write(r + "\n")

    elapsed = time.time() - t0
    print(f"Saved {len(rows) - 1} samples to {args.out} in {elapsed:.2f} s")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
