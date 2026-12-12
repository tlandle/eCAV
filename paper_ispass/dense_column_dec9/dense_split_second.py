#!/usr/bin/env python3
"""dense_split_second.py <run evaluation_output> <vehicle index> : speed of one column vehicle around its contact with
a crossing car, from column_trace.csv, contacts.csv and cross_stream.csv."""
import csv, sys
ev, idx = sys.argv[1], sys.argv[2]
print("cross_stream:", [(r["car"], r["event"], r["step"]) for r in csv.DictReader(open(ev + "/cross_stream.csv"))])
con = [r for r in csv.DictReader(open(ev + "/contacts.csv")) if r["index"] == idx]
print("contacts of vehicle", idx, [(r["step"], r["other_index"], r["other_type"]) for r in con][:6])
rows = [r for r in csv.DictReader(open(ev + "/column_trace.csv")) if r["index"] == idx]
print("columns:", list(rows[0].keys()))
step = int(con[0]["step"]) if con else 0
for r in rows:
    s = int(r["step"])
    if step - 90 <= s <= step + 4 and (s - step) % 6 == 0:
        print({k: r[k] for k in r if k in ("step", "speed", "speed_mps", "v", "x", "y", "brake", "throttle")})
