#!/usr/bin/env python3
"""Compact TARLAND HITL log summary. Usage: python3 tl_summary.py LOG.csv [LAST_N_ROWS]"""
import sys, pandas as pd
df = pd.read_csv(sys.argv[1]); n = int(sys.argv[2]) if len(sys.argv) > 2 else 40
print("rows:", len(df), "| columns with TL data:", [c for c in df.columns if c.startswith("tl_")][:4])
for ev in ("PARAM", "TL_TRANSITION", "TL_STATE_CHANGE", "STATUSTEXT", "PARAM_PROBLEM"):
    if "event" in df and (df.event == ev).any():
        print(f"\n--- {ev} ---")
        print(df[df.event == ev][["elapsed_s", "details"]].to_string(index=False, max_colwidth=150))
t = df[df.event.astype(str).str.contains("TARGET_UPDATE|TICK")].copy()
cols = [c for c in ["elapsed_s", "flight_mode", "drone_relative_alt", "horizontal_error_m",
        "height_above_target_m", "tl_state_name", "tl_dd", "tl_age_s", "tl_cvz"] if c in t.columns]
print(f"\n--- last {n} update rows ---")
print(t[cols].tail(n).round(2).to_string(index=False))
