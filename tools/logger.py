#!/usr/bin/env python3
"""Log Remote ID JSON lines from the ESP32-S3 to a JSONL file and CSV.

Usage: python logger.py [/dev/ttyACM0] [-o rid_log]   (pip install pyserial)
"""
import argparse
import csv
import json
import time

import serial

FIELDS = ["host_time", "t", "src", "mac", "id", "rssi", "ema", "lat", "lon", "alt", "spd", "hdg", "dist", "closing"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?", default="/dev/ttyACM0")
    ap.add_argument("-b", "--baud", type=int, default=115200)
    ap.add_argument("-o", "--out", default="rid_log")
    a = ap.parse_args()

    with serial.Serial(a.port, a.baud, timeout=1) as ser, \
            open(a.out + ".jsonl", "a") as jf, \
            open(a.out + ".csv", "a", newline="") as cf:
        w = csv.DictWriter(cf, FIELDS, extrasaction="ignore")
        if cf.tell() == 0:
            w.writeheader()
        while True:
            line = ser.readline().decode(errors="replace").strip()
            if not line.startswith("{"):
                continue
            try:
                rec = json.loads(line)
            except json.JSONDecodeError:
                continue
            rec["host_time"] = time.strftime("%Y-%m-%dT%H:%M:%S")
            jf.write(json.dumps(rec) + "\n")
            w.writerow(rec)
            jf.flush()
            cf.flush()
            print(f"{rec['host_time']} {rec.get('id') or rec['mac']} rssi={rec['rssi']} "
                  f"ema={rec['ema']} ({rec['lat']},{rec['lon']})")


if __name__ == "__main__":
    main()
