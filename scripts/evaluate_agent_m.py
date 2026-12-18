#!/usr/bin/env python3
"""Direct absolute evaluation of Agent M with an independent RTK reference."""
import argparse
import bisect
import csv
import json
import math
from decimal import Decimal
from pathlib import Path

import numpy as np


def read_est(path):
    result = {}
    count = 0
    with path.open(newline='') as f:
        for r in csv.reader(f):
            if not r or r[0] == 'local_time_ns':
                continue
            if len(r) != 14:
                raise ValueError(f'Unexpected estimate row format: {r[:2]}')
            t = int(Decimal(r[1]))
            p = np.array([float(v) for v in r[2:5]])
            if not np.all(np.isfinite(p)):
                raise ValueError(f'Nonfinite estimate: {t}')
            result[t] = p
            count += 1
    print(f'Agent M estimate rows: {count}; unique: {len(result)}')
    return result


def read_gt(path):
    all_rows = {}
    with path.open(newline='') as f:
        for r in csv.DictReader(f):
            t = int(Decimal(r['gnss_ts_ns']))
            p = np.array([float(r[k]) for k in ('ecef_px','ecef_py','ecef_pz')])
            flags = tuple(int(r[k]) for k in ('valid_fix','fix_type','carr_soln'))
            all_rows[t] = (p,flags)
    fixed = {t:p for t,(p,flags) in all_rows.items() if flags == (1,3,2)}
    if not all(np.all(np.isfinite(p)) for p in fixed.values()):
        raise ValueError('Nonfinite fixed RTK coordinates')
    print(f'GT unique: {len(all_rows)}; RTK-fixed: {len(fixed)}')
    return fixed


def enu(delta, p):
    x,y,z = p
    a = 6378137.0
    f = 1/298.257223563
    e2 = f*(2-f)
    rho = math.hypot(x,y)
    lon = math.atan2(y,x)
    lat = math.atan2(z,rho*(1-e2))
    for _ in range(10):
        n = a/math.sqrt(1-e2*math.sin(lat)**2)
        lat = math.atan2(z+e2*n*math.sin(lat),rho)
    sl,cl,sp,cp = math.sin(lon),math.cos(lon),math.sin(lat),math.cos(lat)
    return np.array([[-sl,cl,0],[-sp*cl,-sp*sl,cp],[cp*cl,cp*sl,sp]]) @ delta


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('run_dir', type=Path)
    ap.add_argument('reference_csv', type=Path)
    ap.add_argument('--tolerance', type=float, default=0.1, help='seconds')
    args = ap.parse_args()
    if not math.isfinite(args.tolerance) or args.tolerance < 0:
        ap.error('tolerance must be finite and nonnegative')
    if not (args.run_dir/'RUN_COMPLETE').is_file():
        raise SystemExit('Missing RUN_COMPLETE: run not validated')
    est = read_est(args.run_dir/'agent_m/gnss_result.csv')
    gt = read_gt(args.reference_csv)
    ts = sorted(est)
    records = []
    lo = 0
    tolerance_ns = round(args.tolerance*1e9)
    for t,p in sorted(gt.items()):
        if lo == len(ts):
            break
        j = bisect.bisect_left(ts,t,lo=lo)
        options = [k for k in (j-1,j) if lo <= k < len(ts)]
        k = min(options,key=lambda k:abs(ts[k]-t))
        dt = abs(ts[k]-t)
        if dt > tolerance_ns:
            continue
        records.append((t,enu(est[ts[k]]-p,p),dt))
        lo = k+1
    if not records:
        raise SystemExit('No matched RTK-fixed epochs')
    e = np.array([r[1] for r in records])
    d = np.linalg.norm(e,axis=1)
    result = dict(
        evaluation_type='direct_absolute_positioning',
        reference_csv=str(args.reference_csv),
        tolerance_s=args.tolerance,
        matched_epochs=len(records),
        first_gnss_ns=records[0][0],last_gnss_ns=records[-1][0],
        duration_s=(records[-1][0]-records[0][0])/1e9,
        rtk_fixed_epochs=len(gt),matched_fraction_of_fixed=len(records)/len(gt),
        horizontal_rmse_m=float(np.sqrt(np.mean(np.sum(e[:,:2]**2,axis=1)))),
        vertical_rmse_m=float(np.sqrt(np.mean(e[:,2]**2))),
        position_3d_rmse_m=float(np.sqrt(np.mean(d**2))),
        vertical_bias_m=float(np.mean(e[:,2])),
        p95_3d_error_m=float(np.percentile(d,95)),
        max_3d_error_m=float(np.max(d)),
        mean_time_difference_ms=float(np.mean([r[2] for r in records])/1e6),
    )
    out=args.run_dir/'evaluation_agent_m.json'
    out.write_text(json.dumps(result,indent=2)+'\n')
    for k,v in result.items(): print(f'{k}: {v}')
    print('REPORT:',out)
    print('AGENT_M_EVALUATION_COMPLETE')

if __name__=='__main__': main()
