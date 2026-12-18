#!/usr/bin/env python3

import csv
import re
import sys
import math
import time
import statistics
from pathlib import Path

BASE = (
    Path.home()
    / "lab/2025.9/DC-GVINS_FINAL_VALIDATION"
)

if len(sys.argv) > 1:
    RUN = Path(sys.argv[1])
else:
    runs = [
        p for p in BASE.glob("DUAL_GVINS_*")
        if (p / "logs/agent_m.log").exists()
    ]
    if not runs:
        raise SystemExit("No experiment found")
    RUN = max(runs, key=lambda p: p.stat().st_mtime)

M = RUN / "agent_m"
N = RUN / "agent_n"

cache = {}
offsets = {}

def scan(path, patterns):
    if not path.exists():
        return

    offset = offsets.get(path, 0)

    if path.stat().st_size < offset:
        offset = 0

    with path.open("rb") as f:
        f.seek(offset)

        while True:
            pos = f.tell()
            raw = f.readline()

            if not raw or not raw.endswith(b"\n"):
                f.seek(pos)
                break

            line = raw.decode(errors="replace")

            for key, token in patterns.items():
                if token in line:
                    cache[key] = line.strip()

        offsets[path] = f.tell()

def latest(key):
    return cache.get(key, "Not available")

def age(path):
    if not path.exists():
        return float("inf")
    return max(0, time.time()-path.stat().st_mtime)

def output_status(path):
    a = age(path)
    if not math.isfinite(a):
        return "WAITING"
    if a > 5:
        return f"STALE ({a:.1f}s)"
    return f"UPDATING ({a:.1f}s ago)"

def weights():
    path = M / "dd_weight_log_full.csv"

    if not path.exists():
        return []

    with path.open("rb") as f:
        header = f.readline().decode().strip()

        pos = max(f.tell(), path.stat().st_size-65536)

        f.seek(pos)

        if pos > len(header):
            f.readline()

        data = f.read()

    lines = data.splitlines()

    if not data.endswith(b"\n"):
        lines = lines[:-1]

    rows = []

    for r in csv.DictReader(
        [header]+[x.decode(errors="replace") for x in lines]
    ):
        try:
            values = {
                k: float(r[k])
                for k in [
                    "w_elev", "w_snr", "w_time",
                    "final_weight", "comm_delay"
                ]
            }

            if all(math.isfinite(v) for v in values.values()):
                rows.append(values)

        except (ValueError, KeyError, TypeError):
            pass

    return rows[-50:]

def show_log(key, token):
    line = latest(key)

    if token in line:
        print(line.split(token,1)[1].strip())
    else:
        print(line)

try:
    while True:

        scan(
            RUN / "logs/agent_m.log",
            {
                "fusion": "DCGVINS_FUSION_STATUS",
                "dd": "DD Summary:",
                "startup": "GLOBAL_STARTUP_STABLE",
                "unstable": "GLOBAL_STARTUP_UNSTABLE",
                "jump": "GLOBAL_POST_STARTUP_JUMP",
                "gain": "DCGVINS_RATIONAL_WEIGHT"
            }
        )

        scan(
            RUN / "logs/bridge.log",
            {
                "peer": "PEER_SOURCE=STANDALONE_GVINS",
                "peer_final": "BRIDGE_FINAL_STATS"
            }
        )

        print("\033[2J\033[H", end="")

        print("="*75)
        print("      DC-GVINS | REAL-TIME COOPERATIVE POSITIONING")
        print("="*75)

        print("Run:", RUN.name)
        print("Time:", time.strftime("%H:%M:%S"))

        print("\n[01] DUAL-AGENT ESTIMATION")

        print("Agent M:",
              output_status(M/"gnss_result.csv"))

        print("Agent N:",
              output_status(N/"gnss_result.csv"))

        print("Startup:", latest("startup"))

        print("\n[02] PEER COMMUNICATION")

        show_log("peer", "PEER_SOURCE=")

        print("Bridge log:", output_status(
            RUN/"logs/bridge.log"
        ))

        print("Final peer status:", latest("peer_final"))

        print("\n[03] DOUBLE-DIFFERENCE CONSTRUCTION")

        show_log("dd", "DD Summary:")

        print("\n[04] ADAPTIVE WEIGHTING")

        show_log("gain", "DCGVINS_RATIONAL_WEIGHT")

        rows = weights()

        if rows:
            for name, field in [
                ("Elevation", "w_elev"),
                ("C/N0", "w_snr"),
                ("Communication", "w_time"),
                ("Final weight", "final_weight")
            ]:
                vals = [r[field] for r in rows]

                print(
                    f"{name:18s} "
                    f"mean={statistics.mean(vals):.3f} "
                    f"median={statistics.median(vals):.3f} "
                    f"range=[{min(vals):.3f},{max(vals):.3f}]"
                )

            delay = statistics.mean(
                r["comm_delay"] for r in rows
            )*1000

            print(f"Mean logged delay: {delay:.2f} ms")
            print("Window:", len(rows), "weight records")

            print("Weight data:",
                  output_status(M/"dd_weight_log_full.csv"))
        else:
            print("Waiting for weight records")

        print("\n[05] ACTUAL FACTOR GRAPH FUSION")

        show_log("fusion", "DCGVINS_FUSION_STATUS")

        print("Estimator log:",
              output_status(RUN/"logs/agent_m.log"))

        print("\n[06] POSITION WARNINGS")

        print("Latest startup reset:", latest("unstable"))
        print("Latest post-startup jump:", latest("jump"))

        print("\n"+"-"*75)
        print("Last known log values; stale data are not live fusion.")
        print("Ctrl+C stops this monitor only.")

        sys.stdout.flush()
        time.sleep(1)

except KeyboardInterrupt:
    print("\nMonitor stopped.")

