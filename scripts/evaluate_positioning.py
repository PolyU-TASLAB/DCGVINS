#!/usr/bin/env python3

import csv
import json
import math
import argparse

from pathlib import Path
from decimal import Decimal
from bisect import bisect_left

import numpy as np

parser = argparse.ArgumentParser()
parser.add_argument("run_dir", type=Path)
parser.add_argument("gt_dir", type=Path)
parser.add_argument("--tolerance", type=float, default=0.1)
args = parser.parse_args()

RUN = args.run_dir
GT = args.gt_dir

assert 0 < args.tolerance <= 1.0

TOL = int(round(args.tolerance * 1e9))

assert (RUN / "RUN_COMPLETE").is_file(), "Run not completed"

def timestamp(value):
    t = int(Decimal(value))
    assert 10**18 <= t < 10**19, ("Unexpected time unit", t)
    return t

def read_est(path):

    data = {}
    rows = 0

    with path.open() as f:

        for row in csv.reader(f):

            if not row:
                continue

            if "gnss_time_ns" in row:
                continue

            assert len(row) >= 5, (path, row)

            t = timestamp(row[1])

            p = np.array(
                list(map(float, row[2:5]))
            )

            assert np.all(np.isfinite(p))

            data[t] = p
            rows += 1

    print(
        path.parent.name,
        "EST_ROWS:", rows,
        "UNIQUE:", len(data),
        "DUPLICATES:", rows-len(data)
    )

    return sorted(data.items())

def read_gt(path):

    data = {}

    with path.open() as f:

        for row in csv.DictReader(f):

            t = timestamp(row["gnss_ts_ns"])

            fixed = (
                int(row["valid_fix"]) == 1
                and int(row["fix_type"]) == 3
                and int(row["carr_soln"]) == 2
            )

            p = np.array([
                float(row["ecef_px"]),
                float(row["ecef_py"]),
                float(row["ecef_pz"])
            ])

            assert np.all(np.isfinite(p))

            data[t] = (p, fixed)

    result = sorted(
        (t, p)
        for t, (p, fixed) in data.items()
        if fixed
    )

    print(
        path.name,
        "GT_UNIQUE:", len(data),
        "RTK_FIXED:", len(result)
    )

    return result

def match(a, b):

    # Monotonic nearest-neighbour matching.
    # Each record can be used at most once.

    times = [item[0] for item in b]
    lo = 0
    pairs = []

    for item in a:

        t = item[0]

        j = bisect_left(times, t, lo=lo)

        candidates = [
            k for k in [j-1, j]
            if lo <= k < len(b)
        ]

        if not candidates:
            continue

        k = min(
            candidates,
            key=lambda k: abs(times[k]-t)
        )

        if abs(times[k]-t) <= TOL:
            pairs.append((item, b[k]))
            lo = k+1

    return pairs

def ecef_error_to_enu(error, reference):

    x, y, z = reference

    a = 6378137.0
    e2 = 6.69437999014e-3

    lon = math.atan2(y, x)
    r = math.hypot(x, y)

    lat = math.atan2(z, r*(1-e2))

    for _ in range(10):

        n = a / math.sqrt(
            1-e2*math.sin(lat)**2
        )

        lat = math.atan2(
            z+e2*n*math.sin(lat), r
        )

    sl, cl = math.sin(lon), math.cos(lon)
    sp, cp = math.sin(lat), math.cos(lat)

    R = np.array([
        [-sl, cl, 0],
        [-sp*cl, -sp*sl, cp],
        [cp*cl, cp*sl, sp]
    ])

    return R @ error

def rmse(x):
    return float(
        np.sqrt(np.mean(np.square(x)))
    )

def show(name, metrics):

    print("\n=====", name, "=====")

    for key, value in metrics.items():

        if isinstance(value, float):
            print(f"{key}: {value:.6f}")
        else:
            print(f"{key}: {value}")

report = {
    "matching_tolerance_s": args.tolerance
}

matched = {}

for agent in ["M", "N"]:

    est = read_est(
        RUN / f"agent_{agent.lower()}"
        / "gnss_result.csv"
    )

    gt = read_gt(
        GT / f"Agent_{agent}_RTK_GT.csv"
    )

    pairs = match(gt, est)

    assert pairs, f"No matched epochs for {agent}"

    errors = np.array([
        ecef_error_to_enu(pe-pg, pg)
        for (tg, pg), (te, pe) in pairs
    ])

    horizontal = np.linalg.norm(
        errors[:, :2], axis=1
    )

    error_3d = np.linalg.norm(
        errors, axis=1
    )

    metrics = {
        "matched_epochs": len(pairs),
        "first_gnss_ns": pairs[0][0][0],
        "last_gnss_ns": pairs[-1][0][0],
        "duration_s": (
            pairs[-1][0][0]-pairs[0][0][0]
        )/1e9,
        "horizontal_rmse_m": rmse(horizontal),
        "vertical_rmse_m": rmse(errors[:, 2]),
        "position_3d_rmse_m": rmse(error_3d),
        "vertical_bias_m": float(
            np.mean(errors[:, 2])
        ),
        "p95_3d_error_m": float(
            np.percentile(error_3d, 95)
        ),
        "max_3d_error_m": float(
            np.max(error_3d)
        ),
        "mean_time_difference_ms": float(
            np.mean([
                abs(tg-te)/1e6
                for (tg, pg), (te, pe) in pairs
            ])
        )
    }

    report[f"agent_{agent}"] = metrics

    show(f"AGENT {agent} ABSOLUTE POSITIONING", metrics)

    matched[agent] = [
        (tg, pg, pe)
        for (tg, pg), (te, pe) in pairs
    ]

relative_pairs = match(
    matched["M"], matched["N"]
)

assert relative_pairs, "No matched relative epochs"

vector_errors = []
length_errors = []
time_offsets = []

for (tm, gm, em), (tn, gn, en) in relative_pairs:

    baseline_gt = gm-gn
    baseline_est = em-en

    vector_errors.append(
        np.linalg.norm(
            baseline_est-baseline_gt
        )
    )

    length_errors.append(
        np.linalg.norm(baseline_est)
        - np.linalg.norm(baseline_gt)
    )

    time_offsets.append(abs(tm-tn)/1e6)

metrics = {
    "matched_epochs": len(relative_pairs),
    "relative_vector_rmse_m": rmse(vector_errors),
    "relative_length_rmse_m": rmse(length_errors),
    "relative_vector_p95_m": float(
        np.percentile(vector_errors, 95)
    ),
    "relative_length_p95_m": float(
        np.percentile(
            np.abs(length_errors), 95
        )
    ),
    "mean_peer_time_difference_ms": float(
        np.mean(time_offsets)
    )
}

report["relative_positioning"] = metrics

show("COOPERATIVE RELATIVE POSITIONING", metrics)

output = RUN / "evaluation_summary.json"

output.write_text(
    json.dumps(report, indent=2)+"\n"
)

print("\nREPORT:", output)
print("POSITIONING_EVALUATION_COMPLETE")

