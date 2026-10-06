#!/usr/bin/env python3
"""Minimal WPILog analyzer for loop/power topics.

Input: CSV(s) made from a .uilog with CougarLog/DRY…… Find the CSV file per topic:
   python -m pip install -r tools/requirements.txt
   cougar-log convert -i logs/foo.wilog              -> CSV in logs/foo.csv/
Then: python tools/log-stats/analyze.py logs/foo.csv --topics "FullCycleMS,BusVoltage"

The goal: p50/p90/p99/max counts > 20 ms, optional simple rows (no heavy deps).
"""
import argparse, csv, sys
from statistics import quantiles

def pick_cols(header, want):
    want = want.lower()
    return [i for i, h in enumerate(header) if want in h.lower()]

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    ap.add_argument("--topics", default="FullCycle,Power")
    a = ap.parse_args()

    with open(a.csv, newline="") as f:
        rows = list(csv.DictReader(f))

    wanted = [t.strip() for t in a.topics.split(",")]
    for w in wanted:
        cols = [k for k in rows[0] if w.lower() in k.lower()] if rows else []
        if not cols:
            print(f"{w}: no such topics")
            continue
        print(f"== {w} ==")
        for c in cols:
            vals = [float(r[c]) for r in rows if r[c] not in ("", None)]
            if not vals: continue
            ordered = sorted(vals)
            def q(p):
                # nearest-rank percentile
                idx = min(len(ordered)-1, int(p*len(ordered)/100))
                return ordered[idx]
            print(f"  {c}: p50={mean(50):.2f} p90={mean(90):.2f} "
                  f"p99={mean(99):.2f} max={ordered[-1]:.2f}")